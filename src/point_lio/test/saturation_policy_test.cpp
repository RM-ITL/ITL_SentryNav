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

TEST(SaturationPolicy, KeepsTheExistingNinetyNinePercentBoundary)
{
  EXPECT_FALSE(point_lio::isAccelerationSaturated(29.699999, 30.0));
  EXPECT_TRUE(point_lio::isAccelerationSaturated(29.7, 30.0));
  EXPECT_TRUE(point_lio::isAccelerationSaturated(-29.7, 30.0));
}

TEST(SaturationPolicy, NonFiniteMeasurementDoesNotInventSaturation)
{
  EXPECT_FALSE(
    point_lio::isAccelerationSaturated(std::numeric_limits<double>::quiet_NaN(), 30.0));
}

}  // namespace
