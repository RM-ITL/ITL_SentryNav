#include "sentry_localization/pose_adapter_math.hpp"

#include <cmath>
#include <sstream>

#include "tf2/LinearMath/Matrix3x3.h"
#include "tf2/LinearMath/Quaternion.h"
#include "tf2/LinearMath/Vector3.h"

#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

namespace sentry_localization
{

bool isFreshAge(double age_s, double timeout_s)
{
  return std::isfinite(age_s) && std::isfinite(timeout_s) && timeout_s >= 0.0 &&
         age_s >= 0.0 && age_s <= timeout_s;
}

double extractYaw(const tf2::Transform & t)
{
  double roll = 0.0;
  double pitch = 0.0;
  double yaw = 0.0;
  tf2::Matrix3x3(t.getRotation()).getRPY(roll, pitch, yaw);
  (void)roll;
  (void)pitch;
  return yaw;
}

std::string validateOdometryFrameContract(
  const nav_msgs::msg::Odometry & input,
  const std::string & expected_parent_frame,
  const std::string & expected_child_frame)
{
  if (
    input.header.frame_id == expected_parent_frame &&
    input.child_frame_id == expected_child_frame)
  {
    return {};
  }

  std::ostringstream diagnostic;
  diagnostic << "unexpected lio odom frames: got " << input.header.frame_id << "->"
             << input.child_frame_id << ", expected " << expected_parent_frame << "->"
             << expected_child_frame;
  return diagnostic.str();
}

FakePoseResult computeFakePose(
  const tf2::Transform & odom_to_liobody,
  const tf2::Transform & liobody_to_big,
  double yaw_init,
  double z_offset)
{
  // 刚体反推到大 yaw 轴心（= 上游 pb2025 gimbal_yaw 路径 / cod 刚体合成）。
  const tf2::Transform odom_to_big = odom_to_liobody * liobody_to_big;
  const tf2::Vector3 & p_big = odom_to_big.getOrigin();

  // fake_yaw_base：轴心竖直正下方 z_offset（底盘高度），水平、仅锁 yaw。
  tf2::Transform odom_to_fake;
  odom_to_fake.setOrigin(tf2::Vector3(p_big.x(), p_big.y(), p_big.z() - z_offset));
  tf2::Quaternion q_fake;
  q_fake.setRPY(0.0, 0.0, yaw_init);
  odom_to_fake.setRotation(q_fake);

  // fake -> big：扫描 yaw 差 + big roll/pitch，平移 z≈z_offset。
  const tf2::Transform fake_to_big = odom_to_fake.inverse() * odom_to_big;

  return FakePoseResult{odom_to_fake, fake_to_big};
}

geometry_msgs::msg::Twist rotateTwistToTargetFrame(
  const geometry_msgs::msg::Twist & input,
  const tf2::Transform & target_to_source)
{
  const auto rotate = [&](const geometry_msgs::msg::Vector3 & vector) {
    return target_to_source.getBasis() * tf2::Vector3(vector.x, vector.y, vector.z);
  };

  const tf2::Vector3 linear = rotate(input.linear);
  const tf2::Vector3 angular = rotate(input.angular);

  geometry_msgs::msg::Twist output;
  output.linear.x = linear.x();
  output.linear.y = linear.y();
  output.linear.z = linear.z();
  output.angular.x = angular.x();
  output.angular.y = angular.y();
  output.angular.z = angular.z();
  return output;
}

nav_msgs::msg::Odometry makeFakeOdometry(
  const nav_msgs::msg::Odometry & input,
  const FakePoseResult & pose,
  const tf2::Transform & fake_to_liobody,
  const std::string & odom_frame,
  const std::string & fake_base_frame)
{
  nav_msgs::msg::Odometry out;
  out.header.stamp = input.header.stamp;
  out.header.frame_id = odom_frame;
  out.child_frame_id = fake_base_frame;
  out.pose.pose.position.x = pose.odom_to_fake.getOrigin().x();
  out.pose.pose.position.y = pose.odom_to_fake.getOrigin().y();
  out.pose.pose.position.z = pose.odom_to_fake.getOrigin().z();
  out.pose.pose.orientation = tf2::toMsg(pose.odom_to_fake.getRotation());
  out.pose.covariance = input.pose.covariance;
  out.twist.twist = rotateTwistToTargetFrame(input.twist.twist, fake_to_liobody);
  out.twist.covariance = input.twist.covariance;
  return out;
}

}  // namespace sentry_localization
