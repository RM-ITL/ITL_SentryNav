// Set_init 初始化姿态解算的回归测试。
//
// 动机（2026-08-28，新哨兵倒置雷达粗仿真落地时发现）：上游在"实测重力与配置重力
// 完全反平行"的分支里返回 rot = -Eye3d。det(-I) = -1，它不是旋转矩阵，会把垃圾
// 灌进四元数转换与 ESKF 的 SO(3) 误差状态运算。倒置安装 + 静止 + 无噪声 IMU
// （Ignition 仿真）会确定性地走进这个分支。
//
// 修复后的契约：
//   1. 任何输入下 |det(rot) - 1| < 1e-9（合法旋转）；
//   2. rot 把 body 系实测重力方向对齐到 world 系配置重力方向（rot * g_body ∝ g_world）；
//   3. 平行（正装水平）与一般倾斜（老哨兵 -58° 侧倾）分支行为不变。

#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <vector>

#include "IMU_Processing.h"

namespace
{

// body 系实测重力方向 -> world 系配置重力方向的对齐残差（单位向量差的范数）。
double alignment_error(const M3D & rot, const V3D & g_body, const V3D & g_world)
{
  const V3D aligned = rot * g_body.normalized();
  return (aligned - g_world.normalized()).norm();
}

class SetInitTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    imu_process_.gravity_ = V3D(0.0, 0.0, -9.81);
  }

  ImuProcess imu_process_;
  V3D tmp_gravity_{V3D::Zero()};
  M3D rot_{M3D::Identity()};
};

TEST_F(SetInitTest, AntiparallelGravityYieldsAProperRotation)
{
  // 倒置静止 + 无噪声 IMU：body 系重力 = (0, 0, +9.81)，与配置的 (0, 0, -9.81)
  // 完全反平行。该分支历史返回 -I（det = -1）。
  // 注：绕任何与重力正交的轴转 π 都能对齐（彼此相差绕重力轴的旋转，初始 yaw
  // 不可观）；实现选“与重力正交且最接近 x 轴”的方向，竖直重力下即 Rx(π)。
  tmp_gravity_ = V3D(0.0, 0.0, 9.81);
  EXPECT_TRUE(imu_process_.Set_init(tmp_gravity_, rot_));

  EXPECT_NEAR(rot_.determinant(), 1.0, 1e-9);
  EXPECT_LT(alignment_error(rot_, tmp_gravity_, imu_process_.gravity_), 1e-9);
  // 竖直重力下的具体 gauge：必须是 Rx(π)（与历史行为逐位一致）。
  const M3D expected = Eigen::DiagonalMatrix<double, 3>(1.0, -1.0, -1.0).toDenseMatrix();
  EXPECT_LT((rot_ - expected).norm(), 1e-12);
}

TEST_F(SetInitTest, AntiparallelGravityWithDustStaysProper)
{
  // 反平行 + 微小横向分量：固定倒置参考轴后只修正微小倾斜，
  // 结果必须是合法旋转且对齐，不能由数值尘埃重新选择航向。
  tmp_gravity_ = V3D(1e-5, -2e-5, 9.81);
  EXPECT_TRUE(imu_process_.Set_init(tmp_gravity_, rot_));

  EXPECT_NEAR(rot_.determinant(), 1.0, 1e-9);
  EXPECT_LT(alignment_error(rot_, tmp_gravity_, imu_process_.gravity_), 1e-9);
}

TEST_F(SetInitTest, ParallelGravityYieldsIdentity)
{
  // 正装水平静止：body 系重力 = (0, 0, -9.81)，与配置平行同向 -> 恒等旋转。
  tmp_gravity_ = V3D(0.0, 0.0, -9.81);
  EXPECT_TRUE(imu_process_.Set_init(tmp_gravity_, rot_));

  EXPECT_NEAR(rot_.determinant(), 1.0, 1e-9);
  EXPECT_LT((rot_ - M3D::Identity()).norm(), 1e-9);
}

TEST_F(SetInitTest, TiltedGravityYieldsProperRotation)
{
  // 老哨兵侧倾 -58.0645°：body 系重力 = -(0, -8.3252, +5.1891)。
  // 历史基线（legacy 仿真）走的就是这个分支，行为必须保持。
  tmp_gravity_ = V3D(0.0, 8.3252, -5.1891);
  EXPECT_TRUE(imu_process_.Set_init(tmp_gravity_, rot_));

  EXPECT_NEAR(rot_.determinant(), 1.0, 1e-9);
  EXPECT_LT(alignment_error(rot_, tmp_gravity_, imu_process_.gravity_), 1e-9);
  const M3D expected = Eigen::AngleAxisd(
    -std::atan2(8.3252, 5.1891), V3D::UnitX()).toRotationMatrix();
  EXPECT_LT((rot_ - expected).norm(), 1e-9);
}

TEST_F(SetInitTest, TiltedGravityAntiparallelUsesOrthogonalAxis)
{
  // 一般（非竖直）重力配置下的反平行分支：固定 Rx(π) 只在 x 轴与重力正交时
  // 碰巧正确；修复后必须绕**与重力正交**的轴转 π。配置重力取倾斜的
  // (1, 1, -1)·|g|，实测重力取其相反数。
  const V3D tilted = V3D(1.0, 1.0, -1.0).normalized() * 9.81;
  imu_process_.gravity_ = tilted;
  tmp_gravity_ = -tilted;
  EXPECT_TRUE(imu_process_.Set_init(tmp_gravity_, rot_));

  EXPECT_NEAR(rot_.determinant(), 1.0, 1e-9);
  EXPECT_LT(alignment_error(rot_, tmp_gravity_, imu_process_.gravity_), 1e-9);
}

TEST_F(SetInitTest, ZeroMeasuredGravityFallsClosedWithoutNaN)
{
  // Set_init 的失败输出保持有限只是最后一道防御；false 才是关键契约，调用方不得
  // 把这个恒等矩阵提交为已初始化状态。
  tmp_gravity_ = V3D(0.0, 0.0, 0.0);
  EXPECT_FALSE(imu_process_.Set_init(tmp_gravity_, rot_));
  EXPECT_TRUE(rot_.allFinite());
  EXPECT_LT((rot_ - M3D::Identity()).norm(), 1e-12);

  tmp_gravity_ = V3D(std::numeric_limits<double>::quiet_NaN(), 0.0, 0.0);
  EXPECT_FALSE(imu_process_.Set_init(tmp_gravity_, rot_));
  EXPECT_TRUE(rot_.allFinite());
  EXPECT_LT((rot_ - M3D::Identity()).norm(), 1e-12);
}

TEST_F(SetInitTest, ZeroConfiguredGravityFailsClosedWithoutNaN)
{
  // 零 gravity 配置已在参数加载时拒绝（fail-fast）；这里防御性验证运行时路径
  // 同样返回 false，不会用恒等姿态假装初始化成功。
  imu_process_.gravity_ = V3D(0.0, 0.0, 0.0);
  tmp_gravity_ = V3D(0.0, 0.0, 9.81);
  EXPECT_FALSE(imu_process_.Set_init(tmp_gravity_, rot_));
  EXPECT_TRUE(rot_.allFinite());
  EXPECT_LT((rot_ - M3D::Identity()).norm(), 1e-12);
}

TEST_F(SetInitTest, NearParallelDustStaysProperRotation)
{
  // 近平行 + 微小横向分量：保留微小倾斜，结果仍须是合法旋转且对齐。
  tmp_gravity_ = V3D(0.0, 0.0, -9.81) + V3D(1e-4, 0.0, 0.0);
  EXPECT_TRUE(imu_process_.Set_init(tmp_gravity_, rot_));

  EXPECT_NEAR(rot_.determinant(), 1.0, 1e-9);
  EXPECT_LT(alignment_error(rot_, tmp_gravity_, imu_process_.gravity_), 1e-6);
}

TEST_F(SetInitTest, NearAntiparallelDustStaysProperRotation)
{
  // 近反平行 + 微小横向分量：固定半周参考后进行微小倾斜修正。
  tmp_gravity_ = V3D(1e-4, 0.0, 9.81);
  EXPECT_TRUE(imu_process_.Set_init(tmp_gravity_, rot_));

  EXPECT_NEAR(rot_.determinant(), 1.0, 1e-9);
  EXPECT_LT(alignment_error(rot_, tmp_gravity_, imu_process_.gravity_), 1e-6);
}

TEST_F(SetInitTest, InvertedHeadingIsStableAcrossSmallInitializationNoise)
{
  // 同一水平倒置安装，两次静止均值只相差 0.0001 g 的横向扰动。
  // 重力不能测绝对航向，但初始化选定的航向基准必须连续；否则 lio_only
  // 即使复现机械起点，重启后的地图也可能相对上次转过 180 度。
  constexpr double kPi = 3.14159265358979323846;
  const M3D nominal = Eigen::DiagonalMatrix<double, 3>(1.0, -1.0, -1.0).toDenseMatrix();
  const M3D big_to_imu =
    (Eigen::AngleAxisd(-kPi / 2.0, V3D::UnitZ()) *
    Eigen::AngleAxisd(kPi, V3D::UnitX())).toRotationMatrix();
  for (int direction = 0; direction < 16; ++direction) {
    const double angle = 2.0 * kPi * direction / 16.0;
    const V3D mean_acceleration(
      1e-4 * std::cos(angle), 1e-4 * std::sin(angle), -1.0);
    SCOPED_TRACE(direction);
    ASSERT_TRUE(imu_process_.Set_init_from_mean_acc(mean_acceleration, 1.0, 9.81, rot_));
    EXPECT_LT(alignment_error(rot_, -mean_acceleration, imu_process_.gravity_), 1e-9);
    EXPECT_NEAR(rot_.determinant(), 1.0, 1e-9);
    EXPECT_LT(Eigen::AngleAxisd(rot_ * nominal.transpose()).angle(), 2e-4);
    const M3D world_to_big = rot_ * big_to_imu.transpose();
    const double yaw = std::atan2(world_to_big(1, 0), world_to_big(0, 0));
    EXPECT_NEAR(yaw, kPi / 2.0, 1e-6);
  }
}

TEST_F(SetInitTest, FiniteHugeGravityVectorsAreNormalizedBeforeProducts)
{
  // 三个分量各自 finite 并不意味着 Eigen::norm() 的平方和 finite。旧路径会在
  // DBL_MAX×DBL_MAX 处溢出，随后把合法的 90° 对齐变成 NaN；新路径应先用 hypot
  // 归一化，再做叉乘/点积。
  const double max_value = std::numeric_limits<double>::max();
  imu_process_.gravity_ = V3D(max_value, 0.0, 0.0);
  tmp_gravity_ = V3D(0.0, max_value, 0.0);

  EXPECT_TRUE(imu_process_.Set_init(tmp_gravity_, rot_));
  EXPECT_TRUE(rot_.allFinite());
  EXPECT_NEAR(rot_.determinant(), 1.0, 1e-9);
  EXPECT_LT((rot_ * V3D(0.0, 1.0, 0.0) - V3D(1.0, 0.0, 0.0)).norm(), 1e-9);
}

TEST_F(SetInitTest, ValidMeanAccelerationInitializesBeforeNormalization)
{
  // 仿真 m/s² 单位：静止倒置 mean_acc=(0,0,-9.81) 应先通过模长门，再归一化。
  const V3D mean_acc(0.0, 0.0, -9.81);
  EXPECT_TRUE(imu_process_.Set_init_from_mean_acc(mean_acc, 9.81, 9.81, rot_));
  EXPECT_TRUE(rot_.allFinite());
  EXPECT_NEAR(rot_.determinant(), 1.0, 1e-9);
}

TEST_F(SetInitTest, InvalidMeanAccelerationFailsClosedBeforeNormalization)
{
  // 自由落体/加计失效：精确零、低于 10% acc_norm 的近零值、NaN 都必须 false；
  // 不能先做 mean_acc/norm 产生 NaN，也不能把微小噪声放大成 1g 后假初始化。
  const std::vector<V3D> invalid_values = {
    V3D::Zero(), V3D(0.0, 0.0, 0.5),
    V3D(std::numeric_limits<double>::quiet_NaN(), 0.0, 0.0)};
  for (const V3D & invalid : invalid_values) {
    rot_.setConstant(std::numeric_limits<double>::quiet_NaN());
    EXPECT_FALSE(imu_process_.Set_init_from_mean_acc(invalid, 9.81, 9.81, rot_));
    EXPECT_TRUE(rot_.allFinite());
    EXPECT_LT((rot_ - M3D::Identity()).norm(), 1e-12);
  }
}

TEST_F(SetInitTest, ResetRearmsInitializationAndFirstFrameMeanBaselineAfterRejection)
{
  // laserMapping 在 Set_init false 后调用 Reset() 并 continue。这里锁住公开可观测的重试状态：
  // 不只 imu_need_init_，首帧均值基线也必须重建；否则坏窗口后的旧 mean_acc 会污染下一轮。
  imu_process_.imu_need_init_ = false;
  imu_process_.after_imu_init_ = true;
  imu_process_.b_first_frame_ = false;
  imu_process_.mean_acc = V3D(1.0, 2.0, 3.0);

  imu_process_.Reset();

  EXPECT_TRUE(imu_process_.imu_need_init_);
  EXPECT_FALSE(imu_process_.after_imu_init_);
  EXPECT_TRUE(imu_process_.b_first_frame_);
  EXPECT_LT(imu_process_.mean_acc.norm(), 1e-12);
}

TEST_F(SetInitTest, InitialGyroBiasUsesFiniteInitializationMean)
{
  // 使用真实 IMU 消息路径收集窗口，避免测试通过访问私有字段伪造结果。
  MeasureGroup measurements;
  measurements.lidar.reset(new PointCloudXYZI());
  for (int index = 0; index < 120; ++index) {
    auto sample = std::make_shared<sensor_msgs::msg::Imu>();
    sample->linear_acceleration.z = -1.0;
    sample->angular_velocity.x = 0.010;
    sample->angular_velocity.y = -0.020;
    sample->angular_velocity.z = 0.030;
    measurements.imu.push_back(sample);
  }
  PointCloudXYZI::Ptr cloud(new PointCloudXYZI());
  imu_process_.Process(measurements, cloud);

  V3D bias = V3D::Constant(std::numeric_limits<double>::quiet_NaN());
  ASSERT_TRUE(imu_process_.initial_gyro_bias(bias));
  EXPECT_NEAR(bias.x(), 0.010, 1e-12);
  EXPECT_NEAR(bias.y(), -0.020, 1e-12);
  EXPECT_NEAR(bias.z(), 0.030, 1e-12);
}

TEST_F(SetInitTest, InitialGyroBiasResetReturnsFiniteZero)
{
  V3D bias = V3D::Constant(std::numeric_limits<double>::quiet_NaN());
  ASSERT_TRUE(imu_process_.initial_gyro_bias(bias));
  EXPECT_LT(bias.norm(), 1e-12);
}

}  // namespace
