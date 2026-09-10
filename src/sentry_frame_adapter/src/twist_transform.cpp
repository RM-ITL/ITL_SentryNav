#include "sentry_frame_adapter/twist_transform.hpp"

#include <cmath>

namespace sentry_frame_adapter
{

bool isFreshAge(double age_s, double timeout_s)
{
  return std::isfinite(age_s) && std::isfinite(timeout_s) && timeout_s >= 0.0 &&
         age_s >= 0.0 && age_s <= timeout_s;
}

geometry_msgs::msg::Twist zeroTwist()
{
  return geometry_msgs::msg::Twist{};
}

geometry_msgs::msg::Twist rotateLinearVelocity(
  const geometry_msgs::msg::Twist & input, double yaw, double cmd_spin)
{
  geometry_msgs::msg::Twist output;
  output.linear.x = input.linear.x * std::cos(yaw) + input.linear.y * std::sin(yaw);
  output.linear.y = -input.linear.x * std::sin(yaw) + input.linear.y * std::cos(yaw);
  output.linear.z = input.linear.z;
  output.angular.z = cmd_spin;
  return output;
}

geometry_msgs::msg::Twist makeAdapterOutput(
  const geometry_msgs::msg::Twist & input, const AdapterInputState & state)
{
  if (!state.has_fresh_joint_state || !state.has_fresh_controller_signal) {
    return zeroTwist();
  }
  return rotateLinearVelocity(input, state.yaw, state.cmd_spin);
}

geometry_msgs::msg::Twist makeCmdVelAdapterOutput(
  const geometry_msgs::msg::Twist & input, const CmdVelAdapterInputState & state)
{
  if (!state.has_valid_tf || !state.has_fresh_tf || !state.has_fresh_cmd_vel) {
    return zeroTwist();
  }
  return rotateLinearVelocity(input, state.yaw, state.cmd_spin);
}

double makeBridgedSpin(double latest_spin, bool received_any, bool input_fresh)
{
  if (!received_any || !input_fresh) {
    return 0.0;
  }
  return latest_spin;
}

}  // namespace sentry_frame_adapter
