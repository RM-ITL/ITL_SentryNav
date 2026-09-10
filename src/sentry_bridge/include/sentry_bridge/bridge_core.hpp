// 与 ROS 无关的纯逻辑，单独拆出来是为了能用 gtest 直接测。
#ifndef SENTRY_BRIDGE__BRIDGE_CORE_HPP_
#define SENTRY_BRIDGE__BRIDGE_CORE_HPP_

#include <cmath>
#include <cstdint>

namespace sentry_bridge
{

/// uint16 回绕安全的差分。电控侧 rx_count_* 允许回绕（协议 §6.6）。
inline uint16_t wrapDelta(uint16_t previous, uint16_t current)
{
  return static_cast<uint16_t>(current - previous);  // 无符号算术天然处理回绕
}

/// 把回绕的 uint16 计数展开成单调递增的 64 位总量。
inline uint64_t extendWrapped(uint64_t extended_total, uint16_t previous_raw, uint16_t current_raw)
{
  return extended_total + wrapDelta(previous_raw, current_raw);
}

/// 对端丢帧总量。
///
/// ⚠ 这里必须用**总量之差**，不能用"每区间差分再截断累加"。
/// 原因：`LinkStatus` 到达时，本地已经又发出了若干帧，而对端的计数快照是更早时刻的
/// ——这些**在途帧**在当前区间里看起来像丢了，下一个区间又会多出来。逐区间截断负值会把
/// 前者留下、把后者丢掉，于是在途偏差单向累积成幻影丢帧（实测 100 ms 周期下每秒虚增几帧）。
///
/// 总量之差没有这个问题：在途帧只造成一个不累积的瞬时偏差。调用方还应传入**滞后一个区间**的
/// 本地总量（见 `sentry_bridge_node.cpp`），把瞬时偏差也消掉。
inline uint64_t peerLossTotal(uint64_t local_sent_total, uint64_t peer_received_total)
{
  return local_sent_total > peer_received_total ? local_sent_total - peer_received_total : 0U;
}

/// 一个下行帧头的对端计数状态（协议 §6.6）。一个帧头一份。
///
/// **为什么需要 `local_baseline`**：`peer_total` 是"自基线以来对端收到的帧数"，从 0 开始累加；
/// 而本地 `tx_frames[0xAn]` 是**进程生命周期内**的绝对总量。两者不同量纲，直接比会把基线
/// 之前的所有本地发送都算成丢帧。正常上电顺序（电控先起、bridge 后开口）下本地总量恰好也
/// 接近 0，所以这个错配平时被 `peerLossTotal` 的截断掩盖 —— 而同一个截断也会把**真实丢帧**
/// 一起吃掉。记住基线时刻的本地总量，两侧就同量纲了。
struct PeerCounter
{
  uint64_t peer_total{0};      ///< 自基线以来对端收到的合法帧数（uint16 展开后）
  uint64_t local_baseline{0};  ///< 建立基线那一刻的本地发送总量
  uint64_t lagged_local{0};    ///< 上一个 LinkStatus 时刻的本地发送总量
  uint16_t prev_raw{0};        ///< 上一次的原始 uint16，用于回绕展开
  bool has_baseline{false};
};

struct PeerLossUpdate
{
  uint64_t lost{0};
  bool rebaselined{false};  ///< 本次建立/重建了基线，`lost` 无意义（恒为 0）
};

/// 用一份 `LinkStatus` 快照更新对端计数，返回**自基线以来**的丢帧总量。
///
/// `local_total` 传本地 `tx_frames[0xAn]` 的当前值 —— 必须只统计**真正写入 fd** 的帧，
/// 否则本地写失败会冒充对端丢帧。
///
/// 三种情形：
/// ① 首次 → 建立基线，返回 0。
/// ② 正常 → 展开 uint16 增量，与**滞后一个区间**的本地量比对（在途帧，见 `peerLossTotal`）。
/// ③ 对端计数器重启 → 重建基线，返回 0，`rebaselined = true`。
///
/// **情形 ③ 是这个函数存在的主要理由。** 判据是"对端收到的合法帧不可能多于我们发出的"。
/// 电控复位后 `rx_count_*` 从 0 重新开始，而 `wrapDelta(50000, 0)` 会把"归零"读成
/// "回绕 +15536"，让 `peer_total` 一次性冲到远超本地总量，此后 `peerLossTotal` 永远截断成 0
/// —— **计数器不是变红，是永久变绿**，这是诊断量最差的失效方向。而 C 板复位、检录上下电
/// 都是常规操作。
///
/// ⚠ 光靠"串口断开重连时重置"不够：USB-TTL 转接板路径（§1 的回退方案）下转接板一直枚举着，
/// MCU 复位不会让 fd 出错，重连钩子根本不会触发。所以判据必须长在数据流里。
///
/// 判据不会误伤真回绕：真回绕要求两次快照之间对端收了 65536+ 帧，而 10 Hz 的 `LinkStatus`
/// 配 50 Hz 下行每区间只有 5 帧。回绕是逐区间小增量累积过去的，`peer_total` 平滑增长。
///
/// ⚠ **灵敏度下限**：滞后一个区间比对的代价是"小于一个区间发送量的持续丢帧看不见"
/// （50 Hz 下行 + 10 Hz LinkStatus ⇒ 约 5 帧）。这是用检出下限换掉在途帧假报警，是有意的
/// 取舍；要更灵敏就得让电控在 `LinkStatus` 里回传快照时刻，那是协议变更。
inline PeerLossUpdate updatePeerCounter(PeerCounter & counter, uint16_t raw, uint64_t local_total)
{
  const auto rebaseline = [&counter, raw, local_total]() {
    counter.peer_total = 0;
    counter.local_baseline = local_total;
    counter.lagged_local = local_total;
    counter.prev_raw = raw;
    counter.has_baseline = true;
  };

  // local_total 倒退不该发生（tx_frames 单调），但诊断量宁可自愈也不要下溢成天文数字
  if (!counter.has_baseline || local_total < counter.local_baseline) {
    rebaseline();
    return PeerLossUpdate{0U, true};
  }

  const uint64_t candidate = extendWrapped(counter.peer_total, counter.prev_raw, raw);
  if (candidate > local_total - counter.local_baseline) {
    rebaseline();
    return PeerLossUpdate{0U, true};
  }

  counter.peer_total = candidate;
  counter.prev_raw = raw;
  const PeerLossUpdate out{
    peerLossTotal(counter.lagged_local - counter.local_baseline, counter.peer_total), false};
  counter.lagged_local = local_total;
  return out;
}

/// 许可位解析（协议 §7.1.1）：无发布者或话题超时时取默认值，**不是**停发帧。
///
/// 这条是有意的：如果没有决策节点就不发 0xA3，电控会在 500 ms 后 fail-closed 把云台关掉，
/// 现场表现为"串口没通"，而实际上是协议按设计关的。帧必须一直发，值可以是 false。
inline bool resolvePermit(bool topic_fresh, bool topic_value, bool default_value)
{
  return topic_fresh ? topic_value : default_value;
}

/// 时间新鲜度。stamp_age_s 为负（时钟回拨）时视为不新鲜——宁可保守。
inline bool isFresh(double stamp_age_s, double timeout_s)
{
  return std::isfinite(stamp_age_s) && std::isfinite(timeout_s) && timeout_s >= 0.0 &&
         stamp_age_s >= 0.0 && stamp_age_s <= timeout_s;
}

/// 把底盘系速度反变换到云台系（协议 §6.6.1 ①）。
///
/// ⚠ 结果只允许进诊断与决策消费者，**严禁接入实时控制链**（§6.6.1 ③）：那会破坏
/// fake_yaw 架构"导航链对底盘朝向无感知"这条核心性质。
struct PlanarVelocity
{
  double vx{0.0};
  double vy{0.0};
};

inline PlanarVelocity chassisToGimbalFrame(double vx, double vy, double yaw_odom)
{
  // 与下行方向 rotateLinearVelocity(input, yaw, ...) 的旋转互逆：
  // 下行 v_chassis = R(+yaw)·v_gimbal，故上行 v_gimbal = R(-yaw)·v_chassis。
  const double c = std::cos(yaw_odom);
  const double s = std::sin(yaw_odom);
  return PlanarVelocity{vx * c + vy * s, -vx * s + vy * c};
}

}  // namespace sentry_bridge

#endif  // SENTRY_BRIDGE__BRIDGE_CORE_HPP_
