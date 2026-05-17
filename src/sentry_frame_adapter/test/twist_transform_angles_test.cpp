#include <cmath>

#include "gtest/gtest.h"
#include "sentry_frame_adapter/twist_transform.hpp"

namespace
{
constexpr double kTolerance = 1e-9;

geometry_msgs::msg::Twist makeTwist(double x, double y)
{
  geometry_msgs::msg::Twist twist;
  twist.linear.x = x;
  twist.linear.y = y;
  twist.angular.z = 99.0;
  return twist;
}

void expectLinear(const geometry_msgs::msg::Twist & twist, double x, double y)
{
  EXPECT_NEAR(twist.linear.x, x, kTolerance);
  EXPECT_NEAR(twist.linear.y, y, kTolerance);
}
}  // namespace

TEST(TwistTransformAngles, HandlesCardinalYawAngles)
{
  const auto zero = sentry_frame_adapter::rotateLinearVelocity(makeTwist(1.0, 2.0), 0.0, 0.3);
  expectLinear(zero, 1.0, 2.0);
  EXPECT_NEAR(zero.angular.z, 0.3, kTolerance);

  const auto positive_half_pi =
    sentry_frame_adapter::rotateLinearVelocity(makeTwist(1.0, 0.0), M_PI_2, 0.0);
  expectLinear(positive_half_pi, 0.0, -1.0);

  const auto negative_half_pi =
    sentry_frame_adapter::rotateLinearVelocity(makeTwist(1.0, 0.0), -M_PI_2, 0.0);
  expectLinear(negative_half_pi, 0.0, 1.0);

  const auto pi = sentry_frame_adapter::rotateLinearVelocity(makeTwist(1.0, -2.0), M_PI, 0.0);
  expectLinear(pi, -1.0, 2.0);
}
