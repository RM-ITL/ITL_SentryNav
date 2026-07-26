#ifndef SENTRY_FRAME_ADAPTER__TWIST_TRANSFORM_HPP_
#define SENTRY_FRAME_ADAPTER__TWIST_TRANSFORM_HPP_

#include "geometry_msgs/msg/twist.hpp"

namespace sentry_frame_adapter
{

struct AdapterInputState
{
  bool has_fresh_joint_state{false};
  bool has_fresh_controller_signal{false};
  double yaw{0.0};
  double cmd_spin{0.0};
};

struct CmdVelAdapterInputState
{
  bool has_valid_tf{false};
  bool has_fresh_tf{true};
  bool has_fresh_cmd_vel{false};
  double yaw{0.0};
  double cmd_spin{0.0};
};

geometry_msgs::msg::Twist zeroTwist();

geometry_msgs::msg::Twist rotateLinearVelocity(
  const geometry_msgs::msg::Twist & input, double yaw, double cmd_spin);

geometry_msgs::msg::Twist makeAdapterOutput(
  const geometry_msgs::msg::Twist & input, const AdapterInputState & state);

geometry_msgs::msg::Twist makeCmdVelAdapterOutput(
  const geometry_msgs::msg::Twist & input, const CmdVelAdapterInputState & state);

/// legacy cmd_spin 桥接的输出判定：输入 stale 或从未收到时输出 0 rad/s。
///
/// 单独抽出以便测试：legacy 决策节点崩溃或掉线时，绝不能让底盘保持上一次自旋命令，
/// 必须显式归零（cmd_vel_adapter 侧的 spin_timeout 只是第二层兜底）。
double makeBridgedSpin(double latest_spin, bool received_any, bool input_fresh);

}  // namespace sentry_frame_adapter

#endif  // SENTRY_FRAME_ADAPTER__TWIST_TRANSFORM_HPP_
