#ifndef SENTRY_LOCALIZATION__POSE_ADAPTER_MATH_HPP_
#define SENTRY_LOCALIZATION__POSE_ADAPTER_MATH_HPP_

#include <string>

#include "geometry_msgs/msg/twist.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "tf2/LinearMath/Transform.h"

namespace sentry_localization
{

/// 检查消息年龄是否严格位于 [0, timeout]；未来时间戳不允许被当作新鲜数据。
bool isFreshAge(double age_s, double timeout_s);

/// pose_adapter 反推结果：odom 链的两条动态 TF。
struct FakePoseResult
{
  /// odom -> fake_yaw_base：位置 = 大 yaw 轴心竖直下方 z_offset（底盘高度），姿态 = 锁定 yaw（roll/pitch=0）。
  tf2::Transform odom_to_fake;
  /// fake_yaw_base -> big_yaw_link：承载云台扫描 yaw 差 + 大 yaw 刚体 roll/pitch，平移 z≈z_offset。
  tf2::Transform fake_to_big;
};

/// 提取 tf2::Transform 绕 z 的 yaw（rad）。
double extractYaw(const tf2::Transform & t);

/// 检查上游 Odometry 的 frame 标签是否满足 Point-LIO 边界契约。
/// 返回空字符串表示通过，否则返回可直接用于健康状态的诊断文本。
std::string validateOdometryFrameContract(
  const nav_msgs::msg::Odometry & input,
  const std::string & expected_parent_frame,
  const std::string & expected_child_frame);

/// 从 LIO body 位姿反推 fake_yaw_base / big_yaw_link 两条 TF。
///
/// 机制等价于上游 pb2025 gimbal_yaw 路径（sensor_scan_generation 的刚体合成）/ cod
/// small_point_lio_node.cpp:75 的刚体换算，但显式把基准帧反推到大 yaw 轴心并锁定 yaw
/// （V1 §5.4 / §6.3）。与 cod 不同：cod 的 base_link 不保证落在旋转轴上，本函数把基准
/// 反推到 big_yaw 轴心（定义在轴上），云台扫描时结构性消除画圆。
///
///   T_odom_big  = T_odom_liobody * T_liobody_big      // 刚体反推到大 yaw 轴心
///   p_fake      = (big.x, big.y, big.z - z_offset)    // 轴心竖直下方底盘高度
///   R_fake      = Rz(yaw_init)                        // 水平基准，仅锁 yaw
///   T_fake_big  = inverse(T_odom_fake) * T_odom_big   // 扫描 yaw 差 + big roll/pitch
///
/// \param odom_to_liobody  LIO 输出的 odom -> LIO body（Point-LIO "body"，即 Mid360 IMU）位姿
/// \param liobody_to_big   LIO body -> big_yaw_link 静态外参（把 LIO 测量点反推到大 yaw 轴心）
/// \param yaw_init         启动锁定的 fake_yaw_base yaw（常量，rad）
/// \param z_offset         big_yaw 轴心到底盘基准的竖直高度（URDF big_yaw_joint origin z，默认 0.20 m）
FakePoseResult computeFakePose(
  const tf2::Transform & odom_to_liobody,
  const tf2::Transform & liobody_to_big,
  double yaw_init,
  double z_offset);

/// 仅按旋转把 Twist 从 source frame 表达到 target frame。
/// target_to_source 的 rotation 表示 source frame 在 target frame 下的姿态。
geometry_msgs::msg::Twist rotateTwistToTargetFrame(
  const geometry_msgs::msg::Twist & input,
  const tf2::Transform & target_to_source);

/// 构造 pose_adapter 输出的 Odometry：pose 使用 fake pose，twist 旋转到 fake frame，covariance 继承输入。
nav_msgs::msg::Odometry makeFakeOdometry(
  const nav_msgs::msg::Odometry & input,
  const FakePoseResult & pose,
  const tf2::Transform & fake_to_liobody,
  const std::string & odom_frame,
  const std::string & fake_base_frame);

}  // namespace sentry_localization

#endif  // SENTRY_LOCALIZATION__POSE_ADAPTER_MATH_HPP_
