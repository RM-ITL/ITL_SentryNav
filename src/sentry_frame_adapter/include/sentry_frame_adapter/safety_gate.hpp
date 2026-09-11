#ifndef SENTRY_FRAME_ADAPTER__SAFETY_GATE_HPP_
#define SENTRY_FRAME_ADAPTER__SAFETY_GATE_HPP_

#include <string>
#include <vector>

#include "geometry_msgs/msg/twist.hpp"

namespace sentry_frame_adapter
{

/// 一路健康源在某一时刻的状态快照。
///
/// 三个字段必须分开表达，不能压成一个 bool：**节点崩溃时不会发出 healthy=false，
/// 它什么都不发**。只看 reported_healthy 的门会在最危险的情况下失效开放（fail open）。
struct SafetySource
{
  std::string name;
  /// false 表示本工况不要求该源（例：仿真里没有 sentry_bridge）。
  bool required{true};
  /// 是否收到过至少一条消息。启动期为 false —— 此时必须拒绝，不能默认放行。
  bool received_any{false};
  /// 最新消息的年龄（秒）。负值表示消息来自当前时钟的未来（/clock 回拨后的旧纪元缓存）。
  double age_s{0.0};
  /// 消息内容自报的健康。
  bool reported_healthy{false};
};

/// 单路源的判定结果。顺序即严重性：Disabled/Ok 放行，其余拒绝。
enum class SafetySourceVerdict
{
  Disabled,
  Ok,
  NoData,
  Stale,
  Unhealthy,
};

/// 判定单路源。`timeout_s` 非有限或为负时一律按 Stale 处理（配置错误不得放行）。
SafetySourceVerdict classifySafetySource(const SafetySource & source, double timeout_s);

/// Twist 的六个分量必须全部是有限值。非有限速度即使来自显式旁通也不能进入执行链。
bool isFiniteTwist(const geometry_msgs::msg::Twist & twist);

struct SafetyGateDecision
{
  /// 瞬时判定：本周期是否允许把上游速度透传。
  bool allow{false};
  /// 全通过时为 "ok"，否则形如 "localization:stale,bridge:unhealthy"（逗号分隔全部失败项）。
  std::string diagnostic;
};

/// 汇总所有源。任一必需源不 Ok 即拒绝（fail closed）。
///
/// 诊断串列出**全部**失败项而不是第一项：现场排障时"定位和桥都挂了"与"只有定位挂了"
/// 是完全不同的处置，只报第一项会把第二个故障藏到第一个修好之后。
SafetyGateDecision evaluateSafetyGate(
  const std::vector<SafetySource> & sources, double timeout_s);

/// 恢复保持计时器状态。
struct RecoveryHoldState
{
  double healthy_for_s{0.0};
};

/// 累积连续健康时长，返回是否已满足恢复保持时间。
///
/// 存在的理由：健康信号在故障边界上会抖动（TF 刚好过期又刚好续上），没有保持时间的门
/// 会跟着抖，把速度切成断续脉冲——那比干脆停住更危险。
///
/// `dt_s` 为负（时钟回拨）时清零重新计时：跨时间纪元累加出来的"已健康 N 秒"是假的。
bool stepRecoveryHold(RecoveryHoldState & state, bool allow_now, double dt_s, double hold_s);

}  // namespace sentry_frame_adapter

#endif  // SENTRY_FRAME_ADAPTER__SAFETY_GATE_HPP_
