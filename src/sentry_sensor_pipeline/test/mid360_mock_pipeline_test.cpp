#include "gtest/gtest.h"
#include "sentry_sensor_pipeline/mid360_message_contract.hpp"
#include "sentry_sensor_pipeline/mid360_mock_pipeline.hpp"

namespace
{

sentry_sensor_pipeline::Mid360MockInput validInput()
{
  sentry_sensor_pipeline::Mid360MockInput input;
  input.has_sample = true;
  input.has_extrinsics = true;
  input.header.frame_id = "mid360_frame";
  input.header.stamp.sec = 42;
  input.width = 16U;
  input.height = 2U;
  input.age_s = 0.01;
  return input;
}

void expectDegraded(
  const sentry_sensor_pipeline::Mid360MockInput & input, const std::string & diagnostic)
{
  const auto output = sentry_sensor_pipeline::normalizeMid360Sample(input);
  EXPECT_FALSE(output.health.healthy);
  EXPECT_TRUE(output.health.degraded);
  EXPECT_EQ(output.health.sensor_name, "mid360");
  EXPECT_EQ(output.health.diagnostic, diagnostic);
}

}  // namespace

TEST(Mid360MockPipeline, NormalizesValidMid360Sample)
{
  const auto output = sentry_sensor_pipeline::normalizeMid360Sample(validInput());
  EXPECT_TRUE(output.health.healthy);
  EXPECT_FALSE(output.health.degraded);
  EXPECT_EQ(output.health.diagnostic, "mid360 normalized");
  EXPECT_EQ(output.cloud.header.frame_id, "big_yaw_link");
  EXPECT_EQ(output.cloud.header.stamp.sec, 42);
  EXPECT_EQ(output.cloud.width, 16U);
  EXPECT_EQ(output.cloud.height, 2U);
  EXPECT_EQ(output.scan.header.frame_id, "big_yaw_link");
  EXPECT_GT(output.scan.angle_increment, 0.0F);
}

TEST(Mid360MockPipeline, DegradesStaleOrAbsentStream)
{
  auto stale = validInput();
  stale.age_s = 0.25;
  expectDegraded(stale, "mid360 stream stale or absent");

  auto absent = validInput();
  absent.has_sample = false;
  expectDegraded(absent, "mid360 stream stale or absent");
}

TEST(Mid360MockPipeline, DegradesMissingExtrinsics)
{
  auto input = validInput();
  input.has_extrinsics = false;
  expectDegraded(input, "mid360 extrinsics missing");
}

TEST(Mid360MockPipeline, DegradesTimestampAnomaly)
{
  auto input = validInput();
  input.timestamp_anomaly = true;
  expectDegraded(input, "mid360 timestamp anomaly");

  auto future = validInput();
  future.age_s = -0.06;
  expectDegraded(future, "mid360 timestamp anomaly");
}

TEST(Mid360MessageContract, RelabelsImuWithoutChangingMeasurement)
{
  sensor_msgs::msg::Imu input;
  input.header.frame_id = "livox_frame";
  input.header.stamp.sec = 42;
  input.angular_velocity.x = 1.25;
  input.linear_acceleration.z = -0.75;
  input.angular_velocity_covariance[0] = 0.02;

  const auto output =
    sentry_sensor_pipeline::normalizeMid360ImuFrame(input, "mid360_imu_frame");

  EXPECT_EQ(output.header.frame_id, "mid360_imu_frame");
  EXPECT_EQ(output.header.stamp.sec, 42);
  EXPECT_DOUBLE_EQ(output.angular_velocity.x, 1.25);
  EXPECT_DOUBLE_EQ(output.linear_acceleration.z, -0.75);
  EXPECT_DOUBLE_EQ(output.angular_velocity_covariance[0], 0.02);
}
