#include <cmath>
#include <limits>

#include <gtest/gtest.h>

#include "sentry_frame_adapter/twist_transform.hpp"

namespace
{

constexpr double kTolerance = 1e-9;

geometry_msgs::msg::Twist makeInputTwist(double linear_x, double linear_y, double angular_z)
{
  geometry_msgs::msg::Twist twist;
  twist.linear.x = linear_x;
  twist.linear.y = linear_y;
  twist.angular.z = angular_z;
  return twist;
}

void expectZeroTwist(const geometry_msgs::msg::Twist & twist)
{
  EXPECT_NEAR(twist.linear.x, 0.0, kTolerance);
  EXPECT_NEAR(twist.linear.y, 0.0, kTolerance);
  EXPECT_NEAR(twist.linear.z, 0.0, kTolerance);
  EXPECT_NEAR(twist.angular.x, 0.0, kTolerance);
  EXPECT_NEAR(twist.angular.y, 0.0, kTolerance);
  EXPECT_NEAR(twist.angular.z, 0.0, kTolerance);
}

}  // namespace

TEST(CmdVelAdapter, RotatesWithTfYawWithoutJointState)
{
  sentry_frame_adapter::CmdVelAdapterInputState state;
  state.has_valid_tf = true;
  state.has_fresh_cmd_vel = true;
  state.yaw = std::acos(-1.0) / 2.0;
  state.cmd_spin = 0.25;

  const auto output = sentry_frame_adapter::makeCmdVelAdapterOutput(makeInputTwist(1.0, 0.0, 9.0), state);

  EXPECT_NEAR(output.linear.x, 0.0, kTolerance);
  EXPECT_NEAR(output.linear.y, -1.0, kTolerance);
  EXPECT_NEAR(output.linear.z, 0.0, kTolerance);
  EXPECT_NEAR(output.angular.z, 0.25, kTolerance);
}

TEST(CmdVelAdapter, DiscardsNav2AngularZAndUsesCmdSpin)
{
  sentry_frame_adapter::CmdVelAdapterInputState state;
  state.has_valid_tf = true;
  state.has_fresh_cmd_vel = true;
  state.yaw = 0.0;
  state.cmd_spin = -0.75;

  const auto output = sentry_frame_adapter::makeCmdVelAdapterOutput(makeInputTwist(0.0, 0.0, 4.2), state);

  EXPECT_NEAR(output.angular.z, -0.75, kTolerance);
}

TEST(CmdVelAdapter, ZerosWhenTfUnavailable)
{
  sentry_frame_adapter::CmdVelAdapterInputState state;
  state.has_valid_tf = false;
  state.has_fresh_cmd_vel = true;
  state.yaw = 0.0;
  state.cmd_spin = 1.0;

  const auto output = sentry_frame_adapter::makeCmdVelAdapterOutput(makeInputTwist(1.0, 2.0, 3.0), state);

  expectZeroTwist(output);
}

TEST(CmdVelAdapter, ZerosWhenTfStale)
{
  sentry_frame_adapter::CmdVelAdapterInputState state;
  state.has_valid_tf = true;
  state.has_fresh_tf = false;
  state.has_fresh_cmd_vel = true;
  state.yaw = 0.0;
  state.cmd_spin = 1.0;

  const auto output = sentry_frame_adapter::makeCmdVelAdapterOutput(makeInputTwist(1.0, 2.0, 3.0), state);

  expectZeroTwist(output);
}

TEST(CmdVelAdapter, ZerosWhenCmdVelStale)
{
  sentry_frame_adapter::CmdVelAdapterInputState state;
  state.has_valid_tf = true;
  state.has_fresh_cmd_vel = false;
  state.yaw = 0.0;
  state.cmd_spin = 1.0;

  const auto output = sentry_frame_adapter::makeCmdVelAdapterOutput(makeInputTwist(1.0, 2.0, 3.0), state);

  expectZeroTwist(output);
}

TEST(CmdVelAdapter, FreshnessRejectsFutureAndInvalidAges)
{
  EXPECT_TRUE(sentry_frame_adapter::isFreshAge(0.0, 0.5));
  EXPECT_TRUE(sentry_frame_adapter::isFreshAge(0.5, 0.5));
  EXPECT_FALSE(sentry_frame_adapter::isFreshAge(-0.001, 0.5));
  EXPECT_FALSE(sentry_frame_adapter::isFreshAge(0.501, 0.5));
  EXPECT_FALSE(
    sentry_frame_adapter::isFreshAge(std::numeric_limits<double>::quiet_NaN(), 0.5));
  EXPECT_FALSE(
    sentry_frame_adapter::isFreshAge(std::numeric_limits<double>::infinity(), 0.5));
}
