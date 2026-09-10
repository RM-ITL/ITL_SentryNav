#include <limits>

#include <gtest/gtest.h>

#include "nav_msgs/msg/odometry.hpp"
#include "sentry_localization/pose_adapter_math.hpp"
#include "tf2/LinearMath/Quaternion.h"
#include "tf2/LinearMath/Vector3.h"

namespace
{
using sentry_localization::computeFakePose;
using sentry_localization::extractYaw;
using sentry_localization::isFreshAge;
using sentry_localization::makeFakeOdometry;
using sentry_localization::validateOdometryFrameContract;

tf2::Transform makeXform(double x, double y, double z, double yaw)
{
  tf2::Transform t;
  t.setOrigin(tf2::Vector3(x, y, z));
  tf2::Quaternion q;
  q.setRPY(0.0, 0.0, yaw);
  t.setRotation(q);
  return t;
}
}  // namespace

// 外参恒等、yaw_init=0、z_offset=0：fake yaw=0，fake->big yaw=0。
TEST(PoseAdapterMath, IdentityCase)
{
  const auto r =
    computeFakePose(makeXform(0, 0, 0, 0), tf2::Transform::getIdentity(), 0.0, 0.0);
  EXPECT_NEAR(extractYaw(r.odom_to_fake), 0.0, 1e-9);
  EXPECT_NEAR(extractYaw(r.fake_to_big), 0.0, 1e-9);
}

TEST(PoseAdapterMath, PointLioFrameContractAcceptsExpectedLabels)
{
  nav_msgs::msg::Odometry input;
  input.header.frame_id = "camera_init";
  input.child_frame_id = "body";

  EXPECT_TRUE(validateOdometryFrameContract(input, "camera_init", "body").empty());
}

TEST(PoseAdapterMath, PointLioFrameContractRejectsSemanticMismatch)
{
  nav_msgs::msg::Odometry input;
  input.header.frame_id = "odom";
  input.child_frame_id = "mid360_frame";

  EXPECT_EQ(
    validateOdometryFrameContract(input, "camera_init", "body"),
    "unexpected lio odom frames: got odom->mid360_frame, expected camera_init->body");
}

// fake yaw 锁定、big 跟随：LIO yaw=0.5、yaw_init=0 -> fake=0、fake->big=0.5。
TEST(PoseAdapterMath, FakeYawLockedBigFollows)
{
  const auto r =
    computeFakePose(makeXform(1.0, 2.0, 0.0, 0.5), tf2::Transform::getIdentity(), 0.0, 0.0);
  EXPECT_NEAR(extractYaw(r.odom_to_fake), 0.0, 1e-9);
  EXPECT_NEAR(extractYaw(r.fake_to_big), 0.5, 1e-9);
  EXPECT_NEAR(r.odom_to_fake.getOrigin().x(), 1.0, 1e-9);
  EXPECT_NEAR(r.odom_to_fake.getOrigin().y(), 2.0, 1e-9);
}

// z_offset：fake 落在 big 竖直下方 z_offset，fake->big 平移 z 恢复 z_offset。
TEST(PoseAdapterMath, ZOffsetDropsToChassisHeight)
{
  const auto r =
    computeFakePose(makeXform(0, 0, 0.3, 0), tf2::Transform::getIdentity(), 0.0, 0.20);
  EXPECT_NEAR(r.odom_to_fake.getOrigin().z(), 0.10, 1e-9);  // 0.3 - 0.20
  EXPECT_NEAR(r.fake_to_big.getOrigin().z(), 0.20, 1e-9);   // big 在 fake 上方 0.20
}

// 核心：云台绕大 yaw 轴心扫描，IMU/LiDAR 画圆，反推后 fake 位置不动（消圆）。
TEST(PoseAdapterMath, PivotStaysFixedDuringGimbalScan)
{
  // 外参：big_yaw 轴心在 lio_body 后方 0.08m（lio_body -> big 平移 -0.08,0,0）。
  const tf2::Transform liobody_to_big = makeXform(-0.08, 0.0, 0.0, 0.0);
  const double yaw_init = 0.0;
  const double z_offset = 0.0;

  // big 轴心固定在 odom 原点，云台 yaw 变化 -> lio_body 绕轴心画半径 0.08 的圆。
  auto liobody_at = [&](double yaw) {
    const tf2::Transform odom_to_big = makeXform(0, 0, 0, yaw);
    return odom_to_big * liobody_to_big.inverse();
  };

  const auto r0 = computeFakePose(liobody_at(0.0), liobody_to_big, yaw_init, z_offset);
  const auto r1 = computeFakePose(liobody_at(1.0), liobody_to_big, yaw_init, z_offset);

  // 反推后 fake 位置严格不动（轴心固定）。
  EXPECT_NEAR(r0.odom_to_fake.getOrigin().x(), 0.0, 1e-9);
  EXPECT_NEAR(r0.odom_to_fake.getOrigin().y(), 0.0, 1e-9);
  EXPECT_NEAR(r1.odom_to_fake.getOrigin().x(), 0.0, 1e-9);
  EXPECT_NEAR(r1.odom_to_fake.getOrigin().y(), 0.0, 1e-9);
  // fake yaw 锁定 0；big 相对 fake 转了 1.0。
  EXPECT_NEAR(extractYaw(r1.odom_to_fake), 0.0, 1e-9);
  EXPECT_NEAR(extractYaw(r1.fake_to_big), 1.0, 1e-9);
}

TEST(PoseAdapterMath, FakeOdometryCarriesRotatedTwistAndCovariance)
{
  nav_msgs::msg::Odometry input;
  input.header.stamp.sec = 12;
  input.pose.covariance[0] = 0.42;
  input.twist.twist.linear.x = 1.0;
  input.twist.twist.angular.z = 2.0;
  input.twist.covariance[0] = 0.84;

  sentry_localization::FakePoseResult pose;
  pose.odom_to_fake = makeXform(3.0, 4.0, 0.2, 0.0);
  pose.fake_to_big = tf2::Transform::getIdentity();

  const auto fake_to_liobody = makeXform(0.0, 0.0, 0.0, M_PI_2);

  const auto output = makeFakeOdometry(input, pose, fake_to_liobody, "odom", "fake_yaw_base");

  EXPECT_EQ(output.header.stamp.sec, 12);
  EXPECT_EQ(output.header.frame_id, "odom");
  EXPECT_EQ(output.child_frame_id, "fake_yaw_base");
  EXPECT_NEAR(output.pose.pose.position.x, 3.0, 1e-9);
  EXPECT_NEAR(output.pose.covariance[0], 0.42, 1e-9);
  EXPECT_NEAR(output.twist.twist.linear.x, 0.0, 1e-9);
  EXPECT_NEAR(output.twist.twist.linear.y, 1.0, 1e-9);
  EXPECT_NEAR(output.twist.twist.angular.z, 2.0, 1e-9);
  EXPECT_NEAR(output.twist.covariance[0], 0.84, 1e-9);
}

TEST(PoseAdapterMath, FreshnessRejectsFutureAndInvalidAges)
{
  EXPECT_TRUE(isFreshAge(0.0, 0.5));
  EXPECT_TRUE(isFreshAge(0.5, 0.5));
  EXPECT_FALSE(isFreshAge(-0.001, 0.5));
  EXPECT_FALSE(isFreshAge(0.501, 0.5));
  EXPECT_FALSE(isFreshAge(std::numeric_limits<double>::quiet_NaN(), 0.5));
  EXPECT_FALSE(isFreshAge(std::numeric_limits<double>::infinity(), 0.5));
}

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
