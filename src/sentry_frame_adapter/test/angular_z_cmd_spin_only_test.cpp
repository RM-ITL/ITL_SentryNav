#include "gtest/gtest.h"
#include "sentry_frame_adapter/twist_transform.hpp"

TEST(AngularZCmdSpinOnly, DiscardsNav2AngularZ)
{
  geometry_msgs::msg::Twist input;
  input.linear.x = 1.0;
  input.angular.z = 4.2;

  sentry_frame_adapter::AdapterInputState state;
  state.has_fresh_joint_state = true;
  state.has_fresh_controller_signal = true;
  state.cmd_spin = -0.75;

  const auto output = sentry_frame_adapter::makeAdapterOutput(input, state);
  EXPECT_DOUBLE_EQ(output.angular.z, -0.75);
}
