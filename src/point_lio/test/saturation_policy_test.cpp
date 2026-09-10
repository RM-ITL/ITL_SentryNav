#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <stdexcept>
#include <vector>

#include "saturation_policy.hpp"

namespace
{

TEST(SaturationPolicy, EmptyOverrideKeepsScalarThresholdOnEveryAxis)
{
  EXPECT_EQ(
    point_lio::resolveSatuAccAxis(30.0, std::vector<double>{}),
    (std::array<double, 3>{30.0, 30.0, 30.0}));
}

TEST(SaturationPolicy, RejectsInvalidScalarThreshold)
{
  const std::vector<double> invalid_thresholds{
    0.0,
    -1.0,
    std::numeric_limits<double>::quiet_NaN(),
    std::numeric_limits<double>::infinity(),
  };

  for (const double threshold : invalid_thresholds) {
    EXPECT_THROW(
      point_lio::resolveSatuAccAxis(threshold, std::vector<double>{}),
      std::invalid_argument);
  }
}

TEST(SaturationPolicy, AcceptsFixedSizeFiniteVectorParameter)
{
  EXPECT_NO_THROW(point_lio::validateFixedSizeFiniteVectorParameter(
    std::vector<double>{0.0, 0.0, -9.81}, 3U, "mapping.gravity"));
}

TEST(SaturationPolicy, RejectsMalformedFixedSizeFiniteVectorParameter)
{
  EXPECT_THROW(
    point_lio::validateFixedSizeFiniteVectorParameter(
      std::vector<double>{0.0, -9.81}, 3U, "mapping.gravity"),
    std::invalid_argument);
  EXPECT_THROW(
    point_lio::validateFixedSizeFiniteVectorParameter(
      std::vector<double>{
        1.0, 0.0, 0.0,
        0.0, std::numeric_limits<double>::quiet_NaN(), 0.0,
        0.0, 0.0, 1.0},
      9U, "mapping.extrinsic_R"),
    std::invalid_argument);
}

TEST(SaturationPolicy, RejectsZeroAndOverflowedVectorNorms)
{
  EXPECT_THROW(
    point_lio::validateNonZeroVectorParameter(
      std::vector<double>{0.0, 0.0, 0.0}, "mapping.gravity"),
    std::invalid_argument);

  // 每个分量都 finite，但 sqrt(DBL_MAX^2 + DBL_MAX^2) 已超出 double；
  // 参数校验必须拒绝它，而不能让下游先溢出成 Inf 再进入动力学。
  const double max_value = std::numeric_limits<double>::max();
  EXPECT_THROW(
    point_lio::validateNonZeroVectorParameter(
      std::vector<double>{max_value, max_value, 0.0}, "mapping.gravity"),
    std::invalid_argument);
  EXPECT_NO_THROW(point_lio::validateNonZeroVectorParameter(
    std::vector<double>{max_value, 0.0, 0.0}, "mapping.gravity"));
}

TEST(SaturationPolicy, RejectsNonFiniteRawImuVectors)
{
  const std::array<double, 3> finite_angular_velocity{0.1, 0.2, 0.3};
  const std::array<double, 3> finite_linear_acceleration{0.0, 0.0, 9.81};
  EXPECT_TRUE(point_lio::areImuMeasurementsFinite(
    finite_angular_velocity, finite_linear_acceleration));

  auto invalid_angular_velocity = finite_angular_velocity;
  invalid_angular_velocity[1] = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(point_lio::areImuMeasurementsFinite(
    invalid_angular_velocity, finite_linear_acceleration));

  auto invalid_linear_acceleration = finite_linear_acceleration;
  invalid_linear_acceleration[2] = std::numeric_limits<double>::infinity();
  EXPECT_FALSE(point_lio::areImuMeasurementsFinite(
    finite_angular_velocity, invalid_linear_acceleration));
}

TEST(SaturationPolicy, ExplicitOverrideKeepsEachAxisIndependent)
{
  EXPECT_EQ(
    point_lio::resolveSatuAccAxis(30.0, std::vector<double>{30.0, 600.0, 45.0}),
    (std::array<double, 3>{30.0, 600.0, 45.0}));
}

TEST(SaturationPolicy, RejectsMalformedExplicitOverride)
{
  EXPECT_THROW(point_lio::resolveSatuAccAxis(30.0, std::vector<double>{30.0, 600.0}), std::invalid_argument);
  EXPECT_THROW(
    point_lio::resolveSatuAccAxis(30.0, std::vector<double>{30.0, 0.0, 600.0}),
    std::invalid_argument);
  EXPECT_THROW(
    point_lio::resolveSatuAccAxis(
      30.0, std::vector<double>{30.0, std::numeric_limits<double>::quiet_NaN(), 600.0}),
    std::invalid_argument);
}

TEST(SaturationPolicy, KeepsTheExistingNinetyNinePercentBoundaryWhenEnabled)
{
  EXPECT_FALSE(point_lio::shouldRejectImuMeasurement(29.699999, 30.0, true));
  EXPECT_TRUE(point_lio::shouldRejectImuMeasurement(29.7, 30.0, true));
  EXPECT_TRUE(point_lio::shouldRejectImuMeasurement(-29.7, 30.0, true));
}

TEST(SaturationPolicy, DisabledSaturationCheckKeepsFiniteMeasurements)
{
  EXPECT_FALSE(point_lio::shouldRejectImuMeasurement(600.0, 30.0, false));
}

TEST(SaturationPolicy, RejectsNonFiniteMeasurementsEvenWhenSaturationCheckIsDisabled)
{
  EXPECT_TRUE(point_lio::shouldRejectImuMeasurement(
    std::numeric_limits<double>::quiet_NaN(), 30.0, false));
  EXPECT_TRUE(point_lio::shouldRejectImuMeasurement(
    std::numeric_limits<double>::infinity(), 30.0, false));
  EXPECT_TRUE(point_lio::shouldRejectImuMeasurement(
    -std::numeric_limits<double>::infinity(), 30.0, false));
}

}  // namespace
