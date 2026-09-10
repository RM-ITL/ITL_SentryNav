#include "gtest/gtest.h"
#include "sentry_localization/localization_contract.hpp"

namespace
{

sentry_localization::LocalizationInput healthyInput()
{
  sentry_localization::LocalizationInput input;
  input.has_mid360_cloud = true;
  input.has_map = true;
  input.has_initial_pose = true;
  input.has_mid360_extrinsics = true;
  input.has_odom_base_contract = true;
  input.mid360_health.sensor_name = "mid360";
  input.mid360_health.healthy = true;
  input.mid360_health.degraded = false;
  input.mid360_health.diagnostic = "mid360 normalized";
  input.header.frame_id = "map";
  input.header.stamp.sec = 42;
  return input;
}

void expectDegraded(
  const sentry_localization::LocalizationInput & input, const std::string & diagnostic)
{
  const auto output = sentry_localization::evaluateLocalizationContract(input);
  EXPECT_TRUE(output.owns_map_to_odom);
  EXPECT_TRUE(output.accepts_relocalization);
  EXPECT_FALSE(output.health.healthy);
  EXPECT_TRUE(output.health.degraded);
  EXPECT_EQ(output.health.sensor_name, "localization");
  EXPECT_EQ(output.health.diagnostic, diagnostic);
}

}  // namespace

TEST(LocalizationContract, HealthyInputsProduceHealthyLocalizationContract)
{
  const auto output = sentry_localization::evaluateLocalizationContract(healthyInput());
  EXPECT_TRUE(output.owns_map_to_odom);
  EXPECT_TRUE(output.accepts_relocalization);
  EXPECT_TRUE(output.health.healthy);
  EXPECT_FALSE(output.health.degraded);
  EXPECT_EQ(output.health.header.frame_id, "map");
  EXPECT_EQ(output.health.header.stamp.sec, 42);
  EXPECT_EQ(output.health.sensor_name, "localization");
  EXPECT_EQ(output.health.diagnostic, "localization contract healthy: map->odom owned");
}

TEST(LocalizationContract, DegradesWhenMid360StreamMissingOrDegraded)
{
  auto missing_cloud = healthyInput();
  missing_cloud.has_mid360_cloud = false;
  expectDegraded(missing_cloud, "mid360 stream missing or degraded");

  auto degraded_sensor = healthyInput();
  degraded_sensor.mid360_health.healthy = false;
  degraded_sensor.mid360_health.degraded = true;
  degraded_sensor.mid360_health.diagnostic = "mid360 stream stale or absent";
  expectDegraded(degraded_sensor, "mid360 stream missing or degraded");
}

TEST(LocalizationContract, DegradesWhenRequiredTfOrExtrinsicsMissing)
{
  auto missing_extrinsics = healthyInput();
  missing_extrinsics.has_mid360_extrinsics = false;
  expectDegraded(missing_extrinsics, "localization required tf or extrinsics missing");

  auto missing_base_contract = healthyInput();
  missing_base_contract.has_odom_base_contract = false;
  expectDegraded(missing_base_contract, "localization required tf or extrinsics missing");
}

TEST(LocalizationContract, DegradesWhenMapOrInitialPoseMissing)
{
  auto missing_map = healthyInput();
  missing_map.has_map = false;
  expectDegraded(missing_map, "localization map missing");

  auto missing_initial_pose = healthyInput();
  missing_initial_pose.has_initial_pose = false;
  expectDegraded(missing_initial_pose, "localization initial pose missing");
}
