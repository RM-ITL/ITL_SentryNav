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

}  // namespace sentry_frame_adapter

#endif  // SENTRY_FRAME_ADAPTER__TWIST_TRANSFORM_HPP_
