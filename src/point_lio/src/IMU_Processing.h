#pragma once
#include <math.h>

#include <cmath>
// #include <deque>
// #include <mutex>
// #include <thread>
#include <csignal>
#include <rclcpp/rclcpp.hpp>
// #include <so3_math.h>
#include <Eigen/Eigen>
// #include "Estimator.h"
#include <common_lib.h>
#include <pcl/common/io.h>
#include <pcl/kdtree/kdtree_flann.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl_conversions/pcl_conversions.h>

#include <Eigen/Eigen>
#include <nav_msgs/msg/odometry.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>

/// *************Preconfiguration

#define MAX_INI_COUNT (100)
const bool time_list(PointType & x, PointType & y);  // {return (x.curvature < y.curvature);};

/// *************IMU Process and undistortion
class ImuProcess
{
public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  ImuProcess();
  ~ImuProcess();

  void Reset();
  void Process(const MeasureGroup & meas, PointCloudXYZI::Ptr pcl_un_);
  void set_gyr_cov(const V3D & scaler);
  void set_acc_cov(const V3D & scaler);
  // 成功才返回 true；失败时 rot 仅写成有限的恒等矩阵供防御，调用方不得提交状态。
  bool Set_init(const Eigen::Vector3d & tmp_gravity, Eigen::Matrix3d & rot);
  // 在归一化 mean_acc 之前做有限性/零模长检查，避免 0/0 先产生 NaN。
  bool Set_init_from_mean_acc(
    const Eigen::Vector3d & mean_acceleration, double expected_acceleration_norm,
    double gravity_magnitude, Eigen::Matrix3d & rot);
  // 返回初始化窗口的陀螺均值。该窗口本来就假设车辆静止；调用方只有在显式启用
  // A/B 诊断开关时才把它作为 ESKF bg 初值，默认行为保持上游兼容。
  bool initial_gyro_bias(Eigen::Vector3d & bias) const;

  MD(12, 12) state_cov = MD(12, 12)::Identity();
  int lidar_type;
  V3D gravity_;
  bool imu_en;
  V3D mean_acc;
  bool imu_need_init_ = true;
  bool after_imu_init_ = false;
  bool b_first_frame_ = true;
  double time_last_scan = 0.0;
  V3D cov_gyr_scale = V3D(0.0001, 0.0001, 0.0001);
  V3D cov_vel_scale = V3D(0.0001, 0.0001, 0.0001);

private:
  void IMU_init(const MeasureGroup & meas, int & N);
  V3D mean_gyr;
  int init_iter_num = 1;
  rclcpp::Logger logger;
};
