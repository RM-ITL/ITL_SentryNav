#include "IMU_Processing.h"

#include <algorithm>
#include <cmath>
// std::max/std::min（Set_init 的归一化点积钳位）

const bool time_list(PointType & x, PointType & y) { return (x.curvature < y.curvature); };

namespace
{

// Eigen::Vector3d::norm() 通常通过 x*x + y*y + z*z 计算；各分量 finite 不代表
// 这个中间平方和不溢出（例如 DBL_MAX, 0, 0）。Set_init 只在归一化后做叉乘/点积，
// 因此这里先用 hypot 的缩放算法求数学模长，再判断模长本身是否仍可表示。
double stable_vector_norm(const V3D & vector)
{
  return std::hypot(std::hypot(vector.x(), vector.y()), vector.z());
}

}  // namespace

void ImuProcess::set_gyr_cov(const V3D & scaler) { cov_gyr_scale = scaler; }

void ImuProcess::set_acc_cov(const V3D & scaler) { cov_vel_scale = scaler; }

ImuProcess::ImuProcess()
: b_first_frame_(true), imu_need_init_(true), logger(rclcpp::get_logger("ImuProcess"))
{
  imu_en = true;
  init_iter_num = 1;
  mean_acc = V3D(0, 0, 0.0);
  mean_gyr = V3D(0, 0, 0);
  after_imu_init_ = false;
  state_cov.setIdentity();
}

ImuProcess::~ImuProcess() {}

void ImuProcess::Reset()
{
  RCLCPP_WARN(logger, "reset ImuProcess");
  mean_acc = V3D(0, 0, 0.0);
  mean_gyr = V3D(0, 0, 0);
  imu_need_init_ = true;
  init_iter_num = 1;
  after_imu_init_ = false;
  b_first_frame_ = true;

  time_last_scan = 0.0;
}

bool ImuProcess::Set_init(const Eigen::Vector3d & tmp_gravity, Eigen::Matrix3d & rot)
{
  /** 1. initializing the gravity, gyro bias, acc and gyro covariance
   ** 2. normalize the acceleration measurenments to unit gravity **/
  // 失败语义必须 fail-closed：恒等矩阵只是防止未初始化内存/NaN 外泄，返回 false
  // 明确禁止调用方把它提交进 ESKF。零 gravity 配置通常已在参数加载时拒绝；这里
  // 仍防御未来动态入口与非有限实测输入。
  const bool finite_inputs = gravity_.allFinite() && tmp_gravity.allFinite();
  const double gravity_norm = stable_vector_norm(gravity_);
  const double tmp_norm = stable_vector_norm(tmp_gravity);
  if (
    !finite_inputs || !std::isfinite(gravity_norm) || !std::isfinite(tmp_norm) ||
    gravity_norm < 1e-9 || tmp_norm < 1e-9)
  {
    RCLCPP_ERROR(
      logger,
      "Set_init: 重力向量异常（|g_cfg|=%.6f, |g_meas|=%.6f），拒绝提交初始姿态",
      gravity_norm, tmp_norm);
    rot = Eye3d;
    return false;
  }
  // 先归一化再计算叉乘/点积，避免三个“各自 finite”的大数在中间乘法中溢出。
  const V3D unit_gravity = gravity_ / gravity_norm;
  const V3D unit_measured = tmp_gravity / tmp_norm;

  M3D pre_rotation = Eye3d;
  if (unit_measured.dot(unit_gravity) < 0.0) {
    // 反向半球先采用只由配置重力决定的固定半周旋转，再解剩余倾斜。
    // 不能仅在“完全反平行”时固定轴：近反平行的最短弧轴由横向噪声决定，
    // 0.0001 g 的扰动就能让两次初始化的 yaw 相差 180 度。lio_only 不会在
    // 重启后修正这份地图旋转，所以必须让倒置附近的航向基准连续。
    //
    // 重力仍不能观测绝对 yaw；这里明确选择一个稳定基准。竖直配置时
    // pre_rotation=Rx(π)，与既有无噪声倒置仿真一致。正向半球不做预旋转，
    // 包括老车 -58° 安装在内，仍使用原来的最短重力对齐旋转。
    V3D candidate = V3D::UnitX();
    if (std::abs(candidate.dot(unit_gravity)) > 0.5 * std::sqrt(2.0)) {
      candidate = V3D::UnitY();
    }
    V3D axis = candidate - candidate.dot(unit_gravity) * unit_gravity;
    const double axis_norm = stable_vector_norm(axis);
    if (!(axis_norm > 1e-12) || !std::isfinite(axis_norm)) {
      RCLCPP_ERROR(logger, "Set_init: 倒置参考旋转轴不可用，拒绝提交初始姿态");
      rot = Eye3d;
      return false;
    }
    axis /= axis_norm;
    pre_rotation = 2.0 * axis * axis.transpose() - Eye3d;
  }

  const V3D pre_aligned = pre_rotation * unit_measured;
  const V3D rotation_axis = pre_aligned.cross(unit_gravity);
  const double align_norm = stable_vector_norm(rotation_axis);
  const double align_cos = std::max(-1.0, std::min(1.0, pre_aligned.dot(unit_gravity)));
  rot = pre_rotation;
  if (align_norm > 1e-12) {
    // 预旋转后夹角至多 90°；atan2 保留近平行时的微小倾斜，避免 acos(1)
    // 的精度损失。左乘把预旋转后的实测重力继续对齐到配置方向。
    // 通用 Exp(v1,v2,v3) 对 1e-5 rad 以下直接返回 I；这里需要保留微小修正。
    rot = Eigen::AngleAxisd(
      std::atan2(align_norm, align_cos), rotation_axis / align_norm).toRotationMatrix() *
      pre_rotation;
  }
  const double determinant = rot.determinant();
  const double orthogonality_error = (rot.transpose() * rot - Eye3d).norm();
  if (
    !rot.allFinite() || !std::isfinite(determinant) || !std::isfinite(orthogonality_error) ||
    std::abs(determinant - 1.0) > 1e-6 || orthogonality_error > 1e-6)
  {
    RCLCPP_ERROR(
      logger,
      "Set_init: 解出的旋转矩阵非法（finite=%d, det=%.9f, orth_err=%.9g），拒绝提交初始姿态",
      rot.allFinite(), determinant, orthogonality_error);
    rot = Eye3d;
    return false;
  }
  return true;
}

bool ImuProcess::Set_init_from_mean_acc(
  const Eigen::Vector3d & mean_acceleration, double expected_acceleration_norm,
  double gravity_magnitude, Eigen::Matrix3d & rot)
{
  const double mean_norm = stable_vector_norm(mean_acceleration);
  // 静止初始化时均值模长应接近 acc_norm（实车单位 g 时约 1，仿真 m/s² 时约 9.81）。
  // 这里只设宽松下界来拒绝自由落体/失效近零值；运动导致的 >1g 不在本修复范围。
  const bool expected_norm_valid =
    std::isfinite(expected_acceleration_norm) && expected_acceleration_norm >= 1e-9;
  const double minimum_observable_norm =
    expected_norm_valid ? expected_acceleration_norm / 10.0 : 0.0;
  if (
    !mean_acceleration.allFinite() || !std::isfinite(mean_norm) || !expected_norm_valid ||
    mean_norm < minimum_observable_norm || !std::isfinite(gravity_magnitude) ||
    gravity_magnitude < 1e-9)
  {
    RCLCPP_ERROR(
      logger,
      "IMU 初始加速度窗口不可用（mean=[%.6f, %.6f, %.6f], |mean|=%.6f, "
      "最低可观=%.6f, |g|=%.6f），拒绝归一化并等待新的初始化窗口",
      mean_acceleration.x(), mean_acceleration.y(), mean_acceleration.z(), mean_norm,
      minimum_observable_norm, gravity_magnitude);
    rot = Eye3d;
    return false;
  }
  const V3D measured_gravity = -mean_acceleration / mean_norm * gravity_magnitude;
  return Set_init(measured_gravity, rot);
}

bool ImuProcess::initial_gyro_bias(Eigen::Vector3d & bias) const
{
  const double norm = stable_vector_norm(mean_gyr);
  if (!mean_gyr.allFinite() || !std::isfinite(norm)) {
    bias = V3D::Zero();
    return false;
  }
  bias = mean_gyr;
  return true;
}

void ImuProcess::IMU_init(const MeasureGroup & meas, int & N)
{
  /** 1. initializing the gravity, gyro bias, acc and gyro covariance
   ** 2. normalize the acceleration measurenments to unit gravity **/
  RCLCPP_INFO(logger, "IMU Initializing: %.1f %%", double(N) / MAX_INI_COUNT * 100);
  V3D cur_acc, cur_gyr;

  if (b_first_frame_) {
    Reset();
    N = 1;
    b_first_frame_ = false;
    const auto & imu_acc = meas.imu.front()->linear_acceleration;
    const auto & gyr_acc = meas.imu.front()->angular_velocity;
    mean_acc << imu_acc.x, imu_acc.y, imu_acc.z;
    mean_gyr << gyr_acc.x, gyr_acc.y, gyr_acc.z;
  }

  for (const auto & imu : meas.imu) {
    const auto & imu_acc = imu->linear_acceleration;
    const auto & gyr_acc = imu->angular_velocity;
    cur_acc << imu_acc.x, imu_acc.y, imu_acc.z;
    cur_gyr << gyr_acc.x, gyr_acc.y, gyr_acc.z;

    mean_acc += (cur_acc - mean_acc) / N;
    mean_gyr += (cur_gyr - mean_gyr) / N;

    N++;
  }
}

void ImuProcess::Process(const MeasureGroup & meas, PointCloudXYZI::Ptr cur_pcl_un_)
{
  if (imu_en) {
    if (meas.imu.empty()) return;

    if (imu_need_init_) {
      {
        /// The very first lidar frame
        IMU_init(meas, init_iter_num);

        imu_need_init_ = true;

        if (init_iter_num > MAX_INI_COUNT) {
          RCLCPP_INFO(logger, "IMU Initializing: %.1f %%", 100.0);
          imu_need_init_ = false;
          *cur_pcl_un_ = *(meas.lidar);
        }
        // *cur_pcl_un_ = *(meas.lidar);
      }
      return;
    }
    if (!after_imu_init_) after_imu_init_ = true;
    *cur_pcl_un_ = *(meas.lidar);
    return;
  } else {
    *cur_pcl_un_ = *(meas.lidar);
    return;
  }
}
