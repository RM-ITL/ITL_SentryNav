// pyright: ignore
#include <cmath>
#include <limits>
#include <string>
#include <vector>

#include "gtest/gtest.h"
#include "sentry_localization/divergence_detector.hpp"

using sentry_localization::DivergenceDetector;
using sentry_localization::DivergenceLimits;

namespace
{

struct Sample
{
  double t;
  double x;
  double y;
  double z;
};

/// 送入一串样本，返回首次判定发散的下标（-1 表示始终正常）。
int feed(DivergenceDetector & d, const std::vector<Sample> & samples)
{
  for (size_t i = 0; i < samples.size(); ++i) {
    const auto & s = samples[i];
    if (d.update(s.t, s.x, s.y, s.z).diverged()) {
      return static_cast<int>(i);
    }
  }
  return -1;
}

/// 以恒定速度沿 +x 直线运动的样本序列，10 Hz。
std::vector<Sample> straightLine(double speed_mps, int frames)
{
  std::vector<Sample> out;
  for (int i = 0; i < frames; ++i) {
    const double t = 0.1 * i;
    out.push_back({t, speed_mps * t, 0.0, 0.0});
  }
  return out;
}

}  // namespace

// ---- 阈值标定的回归锁：下面两组是 2026-08-09 碰撞实验的**实测**轨迹片段 ----

/// run A（撞上障碍物但不旋转，未发散）里帧间速度最高的一段，峰值 1.858 m/s。
/// 这是"健康态最坏情况"：碰撞让估计在 1 s 内退了 0.5 m，但没有发散。
/// 检测器在这段上触发就是误报 —— 会在每次撞墙时把车锁死。
TEST(DivergenceDetectorTest, RealHealthyCollisionSamplesDoNotTrip)
{
  const std::vector<Sample> run_a = {
    {65.2826, -0.00089, 1.34105, 0.00592},
    {65.3687, -0.00091, 1.28340, 0.00407},
    {65.4500, 0.00158, 1.20380, 0.00337},
    {65.5520, 0.00290, 1.05867, 0.00189},
    {65.7000, 0.00515, 0.78383, 0.01106},
    {65.8000, -0.00100, 0.71107, 0.02217},
    {65.9000, -0.00244, 0.67230, 0.02533},
    {66.0000, -0.00498, 0.70328, 0.02406},
  };
  DivergenceDetector d{DivergenceLimits{}};
  EXPECT_EQ(feed(d, run_a), -1);
  EXPECT_FALSE(d.diverged());
}

/// run B（撞上障碍物同时旋转，发散到 8824 m）的起飞段。
/// 帧间速度依次为 0.66 / 0.80 / 3.58 / 5.65 / 8.56 / 11.38 m/s。
/// 默认阈值（5.0 m/s、连续 2 帧）应当在 8.56 那一帧判定，即 t=53.8 —— 而估计
/// 直到 t=54.5 才越出 16x16 m 的房间，所以检出比"肉眼可见地飞出去"早约 0.7 s。
TEST(DivergenceDetectorTest, RealDivergingSamplesTripBeforeLeavingRoom)
{
  const std::vector<Sample> run_b = {
    {53.3000, -0.00455, 0.72181, 0.01779},
    {53.4000, 0.05797, 0.70050, 0.01291},
    {53.4840, 0.03199, 0.76226, 0.01890},
    {53.6000, 0.05914, 1.17463, 0.06091},
    {53.7000, 0.27868, 1.69534, 0.04715},
    {53.8000, 0.71681, 2.43071, 0.02696},
    {53.9000, 1.31177, 3.40080, 0.02783},
    {54.0000, 2.11712, 4.67164, 0.02073},
  };
  DivergenceDetector d{DivergenceLimits{}};
  const int idx = feed(d, run_b);
  ASSERT_GE(idx, 0);
  EXPECT_DOUBLE_EQ(run_b[static_cast<size_t>(idx)].t, 53.8);
  EXPECT_TRUE(d.diverged());
  EXPECT_NE(d.reason().find("frame speed"), std::string::npos);
  // 触发时估计仍在房间内，远未飞出去。
  const auto & s = run_b[static_cast<size_t>(idx)];
  EXPECT_LT(std::sqrt(s.x * s.x + s.y * s.y + s.z * s.z), 15.0);
}

// ---- 速度门 ----

TEST(DivergenceDetectorTest, Nav2MaxSpeedDoesNotTrip)
{
  // Nav2 vx_max = 1.5 m/s，正常导航全速直行不能触发。
  DivergenceDetector d{DivergenceLimits{}};
  EXPECT_EQ(feed(d, straightLine(1.5, 50)), -1);
}

TEST(DivergenceDetectorTest, SingleOverspeedFrameDoesNotTrip)
{
  DivergenceLimits limits;
  limits.max_range_m = 0.0;   // 隔离速度门
  DivergenceDetector d{limits};
  ASSERT_TRUE(d.update(0.0, 0.0, 0.0, 0.0).accepted());
  ASSERT_TRUE(d.update(0.1, 0.0, 0.0, 0.0).accepted());
  // 单帧 10 m/s
  ASSERT_TRUE(d.update(0.2, 1.0, 0.0, 0.0).accepted());
  // 回到正常速度，计数清零
  ASSERT_TRUE(d.update(0.3, 1.05, 0.0, 0.0).accepted());
  EXPECT_FALSE(d.diverged());
}

TEST(DivergenceDetectorTest, TwoConsecutiveOverspeedFramesTrip)
{
  DivergenceLimits limits;
  limits.max_range_m = 0.0;
  DivergenceDetector d{limits};
  ASSERT_TRUE(d.update(0.0, 0.0, 0.0, 0.0).accepted());
  ASSERT_TRUE(d.update(0.1, 1.0, 0.0, 0.0).accepted());    // 10 m/s，第 1 次
  EXPECT_TRUE(d.update(0.2, 2.0, 0.0, 0.0).diverged());    // 10 m/s，第 2 次 -> 触发
  EXPECT_TRUE(d.diverged());
}

TEST(DivergenceDetectorTest, DuplicateTimestampIsDroppedWithoutMovingSpeedBasis)
{
  // dt = 0 的帧不能发布，也不能把它的异常位置变成下一帧的速度基线。
  DivergenceLimits limits;
  limits.max_range_m = 0.0;
  DivergenceDetector d{limits};
  ASSERT_TRUE(d.update(1.0, 0.0, 0.0, 0.0).accepted());
  const auto dropped = d.update(1.0, 5.0, 0.0, 0.0);
  ASSERT_TRUE(dropped.dropped());
  EXPECT_NE(dropped.diagnostic.find("timestamp interval"), std::string::npos);

  // 丢弃帧若错误前移了基线，下面两帧只有 1 m/s，不会发散。
  // 正确基线仍是 x=0，两帧都是 6 m/s，第二帧必须触发。
  ASSERT_TRUE(d.update(2.0, 6.0, 0.0, 0.0).accepted());
  EXPECT_TRUE(d.update(3.0, 12.0, 0.0, 0.0).diverged());
}

TEST(DivergenceDetectorTest, SubMillisecondTimestampIsDroppedWithoutMovingSpeedBasis)
{
  DivergenceLimits limits;
  limits.max_range_m = 0.0;
  DivergenceDetector d{limits};
  ASSERT_TRUE(d.update(1.0, 0.0, 0.0, 0.0).accepted());
  EXPECT_TRUE(d.update(1.0005, 5.0, 0.0, 0.0).dropped());
  ASSERT_TRUE(d.update(2.0, 6.0, 0.0, 0.0).accepted());
  EXPECT_TRUE(d.update(3.0, 12.0, 0.0, 0.0).diverged());
}

// ---- 其它门 ----

TEST(DivergenceDetectorTest, NonFiniteTripsImmediately)
{
  DivergenceDetector d{DivergenceLimits{}};
  const auto result = d.update(0.0, std::numeric_limits<double>::quiet_NaN(), 0.0, 0.0);
  EXPECT_TRUE(result.diverged());
  EXPECT_TRUE(d.diverged());
  EXPECT_NE(result.diagnostic.find("non-finite"), std::string::npos);

  DivergenceDetector d2{DivergenceLimits{}};
  EXPECT_TRUE(d2.update(0.0, 0.0, std::numeric_limits<double>::infinity(), 0.0).diverged());
}

TEST(DivergenceDetectorTest, HeightGateTripsOnSlowClimb)
{
  // 慢速爬升不会触发速度门，必须由高度门兜住：地面机器人爬不到 3 m 以上。
  DivergenceLimits limits;
  limits.max_range_m = 0.0;
  DivergenceDetector d{limits};
  int idx = -1;
  for (int i = 0; i < 200; ++i) {
    const double t = 0.1 * i;
    if (d.update(t, 0.0, 0.0, 0.05 * i).diverged()) {  // 0.5 m/s 上升，不超速度门
      idx = i;
      break;
    }
  }
  ASSERT_GE(idx, 0);
  EXPECT_NE(d.reason().find("height from start"), std::string::npos);
  EXPECT_GT(0.05 * idx, 3.0);
}

TEST(DivergenceDetectorTest, HeightGateIsRelativeToFirstSample)
{
  // 首帧 z 不为 0（LIO 原点未必在地面）时，高度门必须按相对量判，否则一启动就误报。
  DivergenceLimits limits;
  limits.max_range_m = 0.0;
  DivergenceDetector d{limits};
  EXPECT_TRUE(d.update(0.0, 0.0, 0.0, 10.0).accepted());
  EXPECT_TRUE(d.update(0.1, 0.0, 0.0, 10.2).accepted());
  EXPECT_FALSE(d.diverged());
}

TEST(DivergenceDetectorTest, RangeGateChecksFirstFrame)
{
  DivergenceDetector d{DivergenceLimits{}};
  const auto result = d.update(0.0, 101.0, 0.0, 0.0);
  EXPECT_TRUE(result.diverged());
  EXPECT_NE(result.diagnostic.find("range from lio origin"), std::string::npos);
}

TEST(DivergenceDetectorTest, RangeGateCatchesSlowDriftOut)
{
  DivergenceLimits limits;
  limits.max_abs_z_m = 0.0;
  DivergenceDetector d{limits};
  // 1 m/s 匀速远离原点：速度门不触发，靠距离门在 100 m 处兜住。
  const int idx = feed(d, straightLine(1.0, 1500));
  ASSERT_GE(idx, 0);
  EXPECT_NE(d.reason().find("range from lio origin"), std::string::npos);
}

TEST(DivergenceDetectorTest, GatesCanBeDisabled)
{
  DivergenceLimits limits;
  limits.max_speed_mps = 0.0;
  limits.max_abs_z_m = 0.0;
  limits.max_range_m = 0.0;
  DivergenceDetector d{limits};
  EXPECT_EQ(feed(d, straightLine(500.0, 50)), -1);
  EXPECT_FALSE(d.diverged());
}

// ---- 锁存 ----

/// 锁存是刻意设计，不是实现副作用。
///
/// ⚠ 2026-08-12 更正：这里原本写"实测发散后 Point-LIO 进入周期约 61 s、幅度 ±400 m
/// 的极限环，每周期两次扫过原点，不锁存就会在那一刻报回 healthy"。**该论证已作废** ——
/// 对现场 18118 个位姿逐帧复刻三道门，发散后 16389 个采样中没有一帧能三门同时通过
/// （扫回原点时速度中位 40.3 m/s，速度门拦住；速度低于 5 m/s 的时刻 |p| ≈ 440 m，
/// 距离门拦住）。详见 divergence_detector.hpp 的说明。
///
/// 本用例测的是**锁存语义本身**：一旦判定发散，即便后续位姿回到看起来完全正常的状态
/// （这里构造成静止在原点，是比真实轨迹更苛刻的情形），也必须继续报发散。
/// 保留它的理由是地图已被污染，位姿不能自证；而不是"实测轨迹会骗过检测器"。
TEST(DivergenceDetectorTest, LatchesEvenWhenPoseLooksNormalAgain)
{
  DivergenceLimits limits;
  limits.max_range_m = 0.0;
  DivergenceDetector d{limits};
  ASSERT_TRUE(d.update(0.0, 0.0, 0.0, 0.0).accepted());
  ASSERT_TRUE(d.update(0.1, 1.0, 0.0, 0.0).accepted());
  ASSERT_TRUE(d.update(0.2, 2.0, 0.0, 0.0).diverged());
  ASSERT_TRUE(d.diverged());

  // 位姿回到原点且静止：看起来完全正常，但必须继续报发散。
  for (int i = 0; i < 50; ++i) {
    EXPECT_TRUE(d.update(0.3 + 0.1 * i, 0.0, 0.0, 0.0).diverged());
  }
  EXPECT_TRUE(d.diverged());
}

TEST(DivergenceDetectorTest, UnlatchedModeCanRecover)
{
  DivergenceLimits limits;
  limits.latch = false;
  limits.max_range_m = 0.0;
  DivergenceDetector d{limits};
  ASSERT_TRUE(d.update(0.0, 0.0, 0.0, 0.0).accepted());
  ASSERT_TRUE(d.update(0.1, 1.0, 0.0, 0.0).accepted());
  ASSERT_TRUE(d.update(0.2, 2.0, 0.0, 0.0).diverged());
  // 速度回到正常后不再报错。
  EXPECT_TRUE(d.update(0.3, 2.05, 0.0, 0.0).accepted());
  EXPECT_FALSE(d.diverged());
}

TEST(DivergenceDetectorTest, ResetClearsLatch)
{
  DivergenceDetector d{DivergenceLimits{}};
  ASSERT_TRUE(d.update(0.0, 0.0, 0.0, 0.0).accepted());
  ASSERT_TRUE(d.update(0.1, 1.0, 0.0, 0.0).accepted());
  ASSERT_TRUE(d.update(0.2, 2.0, 0.0, 0.0).diverged());
  ASSERT_TRUE(d.diverged());

  d.reset();
  EXPECT_FALSE(d.diverged());
  EXPECT_TRUE(d.reason().empty());
  // 复位后首帧重新建立基准，不能拿旧位姿算速度。
  EXPECT_TRUE(d.update(0.3, 100.0, 0.0, 0.0).accepted());
}

// ---- 四元数合法性 ----
//
// 三道位置门完全看不见姿态失效，而 pose_adapter 随后会把四元数交给 tf2::fromMsg。
// 这几条锁的是"不合法的四元数不得流进 TF 树"，**不是**姿态漂移检测 ——
// 后者需要外部参考，本检测器不承担，见头文件的定位说明。

TEST(DivergenceDetectorTest, NonFiniteOrientationTripsImmediately)
{
  DivergenceDetector d{DivergenceLimits{}};
  const auto result = d.update(
    0.0, 0.0, 0.0, 0.0, std::numeric_limits<double>::quiet_NaN(), 0.0, 0.0, 1.0);
  EXPECT_TRUE(result.diverged());
  EXPECT_TRUE(d.diverged());
  EXPECT_NE(result.diagnostic.find("orientation"), std::string::npos);
}

TEST(DivergenceDetectorTest, DegenerateZeroQuaternionTrips)
{
  // 全零四元数在 tf2 归一化时会变成 NaN，整棵 TF 树跟着烂掉。
  DivergenceDetector d{DivergenceLimits{}};
  const auto result = d.update(0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0);
  EXPECT_TRUE(result.diverged());
  EXPECT_TRUE(d.diverged());
  EXPECT_NE(result.diagnostic.find("norm"), std::string::npos);
}

TEST(DivergenceDetectorTest, NormalizedQuaternionDoesNotTrip)
{
  // 绕 z 转 90° 的单位四元数：正常输出不得误触发。
  DivergenceDetector d{DivergenceLimits{}};
  const double s = std::sqrt(0.5);
  EXPECT_TRUE(d.update(0.0, 0.0, 0.0, 0.0, 0.0, 0.0, s, s).accepted());
  EXPECT_FALSE(d.diverged());
}

TEST(DivergenceDetectorTest, OrientationDefaultsToIdentityWhenOmitted)
{
  // 省略四元数的重载按单位四元数处理，纯位置用例不受姿态检查影响。
  DivergenceDetector d{DivergenceLimits{}};
  EXPECT_TRUE(d.update(0.0, 0.0, 0.0, 0.0).accepted());
  EXPECT_FALSE(d.diverged());
}

// ---- 两级复位：resetHistory() vs reset() ----
//
// 这两条锁住的是 2026-08-12 定死的语义分歧点，**不要凭直觉改回去**：
// 时钟回拨走 resetHistory()（丢历史、保留锁存），因为回拨不重启 Point-LIO，
// ivox 地图没有因此变干净；只有显式复位（节点侧 ~/reset_divergence）才解锁。
// 完整理由见 divergence_detector.hpp 的类注释。

TEST(DivergenceDetectorTest, ResetHistoryKeepsLatch)
{
  DivergenceDetector d{DivergenceLimits{}};
  ASSERT_TRUE(d.update(0.0, 0.0, 0.0, 0.0).accepted());
  ASSERT_TRUE(d.update(0.1, 1.0, 0.0, 0.0).accepted());
  ASSERT_TRUE(d.update(0.2, 2.0, 0.0, 0.0).diverged());
  ASSERT_TRUE(d.diverged());
  const std::string latched_reason = d.reason();

  d.resetHistory();
  EXPECT_TRUE(d.diverged()) << "回拨不得解锁：地图仍是脏的";
  EXPECT_EQ(d.reason(), latched_reason) << "锁存原因必须原样保留，供健康诊断复述";

  // 新纪元的帧照样被锁存挡住，返回的仍是原锁存原因。
  const auto result = d.update(0.0, 0.0, 0.0, 0.0);
  EXPECT_TRUE(result.diverged());
  EXPECT_EQ(result.diagnostic, latched_reason);
}

TEST(DivergenceDetectorTest, ResetHistoryDropsStaleVelocityBasis)
{
  // resetHistory() 的正事：丢掉旧纪元的 prev 位姿/时间戳。不丢的话，回拨后
  // 用新纪元 stamp 减旧纪元 stamp 会得到负 dt 或巨大位移，算出假的超速。
  DivergenceLimits limits;
  limits.latch = false;  // 隔离出"历史"这一维，不让锁存干扰断言
  DivergenceDetector d{limits};

  ASSERT_TRUE(d.update(100.0, 0.0, 0.0, 0.0).accepted());
  ASSERT_TRUE(d.update(100.1, 0.05, 0.0, 0.0).accepted());
  ASSERT_FALSE(d.diverged());

  d.resetHistory();

  // 回拨到 t=0 且位置跳到 50 m 外：若 prev 没被丢掉，这一帧会算出天文数字的速度。
  // 丢掉之后它只是"新基准的首帧"，不产生任何判定。
  EXPECT_TRUE(d.update(0.0, 50.0, 0.0, 0.0).accepted());
  EXPECT_FALSE(d.diverged());
  // 紧接着的正常帧也不该触发（基准已重建）。
  EXPECT_TRUE(d.update(0.1, 50.05, 0.0, 0.0).accepted());
  EXPECT_FALSE(d.diverged());
}

TEST(DivergenceDetectorTest, ResetHistoryRebasesHeightGate)
{
  // z 门是相对首帧的。回拨后新纪元的 z 基准必须重建，否则跨纪元比较会误触发。
  DivergenceLimits limits;
  limits.max_speed_mps = 0.0;  // 只留 z 门
  limits.max_range_m = 0.0;
  DivergenceDetector d{limits};

  ASSERT_TRUE(d.update(0.0, 0.0, 0.0, 10.0).accepted());
  ASSERT_TRUE(d.update(0.1, 0.0, 0.0, 11.0).accepted());
  ASSERT_FALSE(d.diverged());

  d.resetHistory();

  // 新纪元从 z=100 起步：相对**新**基准没超，不该触发。
  EXPECT_TRUE(d.update(0.0, 0.0, 0.0, 100.0).accepted());
  EXPECT_TRUE(d.update(0.1, 0.0, 0.0, 101.0).accepted());
  EXPECT_FALSE(d.diverged());
  // 相对新基准超过 3.0 m 才触发。
  EXPECT_TRUE(d.update(0.2, 0.0, 0.0, 104.0).diverged());
}
