#include "gtest/gtest.h"
#include "sentry_frame_adapter/twist_transform.hpp"

TEST(ControllerInactiveOutputsZero, ZerosVelocityWhenHeartbeatIsStale)
{
  geometry_msgs::msg::Twist input;
  input.linear.x = -2.0;
  input.linear.y = 0.5;

  sentry_frame_adapter::AdapterInputState state;
  state.has_fresh_joint_state = true;
  state.has_fresh_controller_signal = false;
  state.cmd_spin = 2.0;

  const auto output = sentry_frame_adapter::makeAdapterOutput(input, state);
  EXPECT_DOUBLE_EQ(output.linear.x, 0.0);
  EXPECT_DOUBLE_EQ(output.linear.y, 0.0);
  EXPECT_DOUBLE_EQ(output.angular.z, 0.0);
}
