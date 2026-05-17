#include "gtest/gtest.h"
#include "sentry_frame_adapter/twist_transform.hpp"

TEST(MissingJointStateOutputsZero, DoesNotFreezeLastNonzeroVelocity)
{
  geometry_msgs::msg::Twist input;
  input.linear.x = 1.0;
  input.linear.y = 2.0;
  input.angular.z = 3.0;

  sentry_frame_adapter::AdapterInputState state;
  state.has_fresh_joint_state = false;
  state.has_fresh_controller_signal = true;
  state.cmd_spin = 1.0;

  const auto output = sentry_frame_adapter::makeAdapterOutput(input, state);
  EXPECT_DOUBLE_EQ(output.linear.x, 0.0);
  EXPECT_DOUBLE_EQ(output.linear.y, 0.0);
  EXPECT_DOUBLE_EQ(output.linear.z, 0.0);
  EXPECT_DOUBLE_EQ(output.angular.z, 0.0);
}
