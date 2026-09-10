#ifndef SENTRY_FRAME_ADAPTER__CMD_SPIN_BRIDGE_NODE_HPP_
#define SENTRY_FRAME_ADAPTER__CMD_SPIN_BRIDGE_NODE_HPP_

#include <memory>
#include <string>

#include "example_interfaces/msg/float32.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/float64.hpp"

namespace sentry_frame_adapter
{

/// cmd_spin_bridge：把 legacy `sentry_decision` 的自旋命令翻译成本仓接口契约。
///
/// 存在原因（两个独立的不兼容点，均已实测确认）：
///  1. 类型不匹配：上游 `sentry_decision` 发布
///     `example_interfaces/msg/Float32`（sentry_state_machine.cpp:109），而
///     `NAVIGATION_INTERFACE.md §3.2` 与 `cmd_vel_adapter` 都要求
///     `std_msgs/msg/Float64`。跨包跨类型，topic 根本不会建立连接。
///  2. 频率不匹配：状态机只在状态切换时发布一次，而 `cmd_vel_adapter` 的
///     `spin_timeout_s` 默认 0.2 s，之后就把 angular.z 归零。即使类型对上，
///     自旋命令也只能生效 0.2 s。
///
/// 本节点订阅 legacy topic，按固定频率把最近一次命令重发为契约类型，并保留
/// 显式的失效语义：超过 `input_timeout_s` 未收到新命令则持续发 0（fail-safe），
/// 不做无限保持。上游 symlink 包按 MANIFEST 规则只读，故修复落在本仓边界层。
class CmdSpinBridgeNode : public rclcpp::Node
{
public:
  explicit CmdSpinBridgeNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

private:
  void onLegacySpin(example_interfaces::msg::Float32::ConstSharedPtr msg);
  void onTick();

  std::string input_topic_;
  std::string output_topic_;
  double input_timeout_s_{1.0};

  double latest_spin_rad_s_{0.0};
  bool received_any_{false};
  rclcpp::Time last_input_time_;

  rclcpp::Subscription<example_interfaces::msg::Float32>::SharedPtr legacy_sub_;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr spin_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace sentry_frame_adapter

#endif  // SENTRY_FRAME_ADAPTER__CMD_SPIN_BRIDGE_NODE_HPP_
