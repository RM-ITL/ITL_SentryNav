#include <chrono>
#include <functional>
#include <memory>
#include <thread>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "sentry_interfaces/msg/obstacle_cloud_status.hpp"
#include "sentry_interfaces/point_provenance.hpp"
#include "terrain_analysis/obstacle_cloud_input.hpp"
#include "gtest/gtest.h"

namespace {

class ObstacleCloudInputTest : public ::testing::Test {
protected:
  static void SetUpTestSuite() {
    if (!rclcpp::ok()) {
      int argc = 0;
      rclcpp::init(argc, nullptr);
    }
  }

  static void TearDownTestSuite() {
    if (rclcpp::ok()) {
      rclcpp::shutdown();
    }
  }
};

sentry_interfaces::msg::ObstacleCloudStatus statusFor(int64_t header_ns,
                                                      int64_t interval_start_ns,
                                                      int64_t interval_end_ns,
                                                      uint32_t generation = 0) {
  sentry_interfaces::msg::ObstacleCloudStatus status;
  status.header.stamp = terrain_analysis::nsToStamp(header_ns);
  status.header.frame_id = "camera_init";
  status.interval_start = terrain_analysis::nsToStamp(interval_start_ns);
  status.interval_end = terrain_analysis::nsToStamp(interval_end_ns);
  status.reset_generation = generation;
  status.input_points = 1;
  status.output_points = 1;
  status.healthy = true;
  status.complete = true;
  status.degraded = false;
  return status;
}

sensor_msgs::msg::PointCloud2 cloudFor(int64_t header_ns,
                                       int64_t measurement_ns, int64_t frame_ns,
                                       int64_t expiry_ns, uint32_t index = 7,
                                       uint32_t generation = 0,
                                       int64_t interval_ns = 1000000000LL) {
  sentry_interfaces::ProvenancePoint point;
  point.x = 1.0f;
  point.y = -0.2f;
  point.z = 0.25f;
  point.intensity = 0.25f;
  point.source.measurement_ns = measurement_ns;
  point.source.frame_ns = frame_ns;
  point.source.index = index;
  point.source.generation = generation;
  point.source.interval_ns = interval_ns;
  point.expiry_ns = expiry_ns;
  std_msgs::msg::Header header;
  header.stamp = terrain_analysis::nsToStamp(header_ns);
  header.frame_id = "odom";
  return sentry_interfaces::provenanceCloud({point}, header);
}

sensor_msgs::msg::PointCloud2 emptyCloudFor(int64_t header_ns)
{
  std_msgs::msg::Header header;
  header.stamp = terrain_analysis::nsToStamp(header_ns);
  header.frame_id = "odom";
  return sentry_interfaces::provenanceCloud({}, header);
}

void spinUntil(rclcpp::Node::SharedPtr node,
               const std::function<bool()> &predicate) {
  for (int i = 0; i < 50 && !predicate(); ++i) {
    rclcpp::spin_some(node);
    std::this_thread::sleep_for(std::chrono::milliseconds(2));
  }
}

TEST_F(ObstacleCloudInputTest, PairsStatusAndCloudAndRetainsProducerExpiry) {
  auto node = std::make_shared<rclcpp::Node>("obstacle_cloud_input_pair_test");
  terrain_analysis::ObstacleCloudInput input;
  input.configure(node, true);
  auto cloud_pub = node->create_publisher<sensor_msgs::msg::PointCloud2>(
      "registered_scan_obstacles", rclcpp::SensorDataQoS());
  auto status_pub =
      node->create_publisher<sentry_interfaces::msg::ObstacleCloudStatus>(
          "obstacle_cloud_status", 10);
  const auto cloud =
      cloudFor(2000000000LL, 1500000000LL, 1000000000LL, 2500000000LL);
  const auto status = statusFor(2000000000LL, 1000000000LL, 2100000000LL);
  spinUntil(node, [&]() {
    cloud_pub->publish(cloud);
    status_pub->publish(status);
    return input.ready(2100000000LL);
  });

  ASSERT_TRUE(input.ready(2100000000LL));
  const auto result = input.take(2100000000LL);
  ASSERT_TRUE(result.paired);
  ASSERT_TRUE(result.available);
  ASSERT_EQ(result.members.size(), 1U);
  EXPECT_EQ(result.members.front().source_time_ns, 1500000000LL);
  EXPECT_EQ(result.members.front().expiry_ns, 2500000000LL);
  EXPECT_EQ(result.members.front().origin.index, 7U);
  EXPECT_EQ(result.members.front().origin.interval_ns, 1000000000LL);
}

TEST_F(ObstacleCloudInputTest, MissingIdentityOrWrongGenerationFailsClosed) {
  auto node =
      std::make_shared<rclcpp::Node>("obstacle_cloud_input_reject_test");
  terrain_analysis::ObstacleCloudInput input;
  input.configure(node, true);
  auto cloud_pub = node->create_publisher<sensor_msgs::msg::PointCloud2>(
      "registered_scan_obstacles", rclcpp::SensorDataQoS());
  auto status_pub =
      node->create_publisher<sentry_interfaces::msg::ObstacleCloudStatus>(
          "obstacle_cloud_status", 10);
  spinUntil(node, [&]() {
    cloud_pub->publish(
        cloudFor(5000000000LL, 4500000000LL, 4000000000LL, 5500000000LL,
                 sentry_interfaces::no_point_identity, 1, 4000000000LL));
    status_pub->publish(statusFor(5000000000LL, 4000000000LL, 6000000000LL, 1));
    return input.ready(6000000000LL);
  });

  ASSERT_TRUE(input.ready(6000000000LL));
  const auto result = input.take(6000000000LL);
  EXPECT_TRUE(result.paired);
  EXPECT_FALSE(result.available);
  EXPECT_EQ(result.diagnostic, "obstacle_provenance_invalid");
}

TEST_F(ObstacleCloudInputTest, ProducerRejectionIsReadyWithoutACloudAndKeepsDiagnostic) {
  auto node =
      std::make_shared<rclcpp::Node>("obstacle_cloud_input_terminal_reject_test");
  terrain_analysis::ObstacleCloudInput input;
  input.configure(node, true);
  auto status_pub =
      node->create_publisher<sentry_interfaces::msg::ObstacleCloudStatus>(
          "obstacle_cloud_status", 10);
  auto status = statusFor(9000000000LL, 8000000000LL, 10000000000LL, 2);
  status.healthy = false;
  status.complete = false;
  status.degraded = true;
  status.output_points = 0;
  status.missing_trajectory_points = 1;
  status.diagnostic = "trajectory_uncovered_tail";
  spinUntil(node, [&]() {
    status_pub->publish(status);
    return input.ready(10000000000LL);
  });

  ASSERT_TRUE(input.ready(10000000000LL));
  const auto result = input.take(10000000000LL);
  EXPECT_TRUE(result.paired);
  EXPECT_FALSE(result.available);
  EXPECT_EQ(result.reset_generation, 2U);
  EXPECT_EQ(result.source_frame_ns, 8000000000LL);
  EXPECT_EQ(result.diagnostic, "trajectory_uncovered_tail");
}

TEST_F(ObstacleCloudInputTest, OlderGenerationAfterResetFailsClosed) {
  auto node =
      std::make_shared<rclcpp::Node>("obstacle_cloud_input_generation_test");
  terrain_analysis::ObstacleCloudInput input;
  input.configure(node, true);
  auto status_pub =
      node->create_publisher<sentry_interfaces::msg::ObstacleCloudStatus>(
          "obstacle_cloud_status", 10);

  auto newest = statusFor(11000000000LL, 10000000000LL, 12000000000LL, 3);
  newest.healthy = false;
  newest.complete = false;
  newest.degraded = true;
  newest.output_points = 0;
  newest.diagnostic = "trajectory_reset_or_invalid";
  spinUntil(node, [&]() {
    status_pub->publish(newest);
    return input.ready(12000000000LL);
  });
  EXPECT_EQ(input.take(12000000000LL).diagnostic, "trajectory_reset_or_invalid");

  auto stale = statusFor(13000000000LL, 12000000000LL, 14000000000LL, 2);
  stale.healthy = false;
  stale.complete = false;
  stale.degraded = true;
  stale.output_points = 0;
  stale.diagnostic = "trajectory_uncovered_start";
  spinUntil(node, [&]() {
    status_pub->publish(stale);
    return input.ready(14000000000LL);
  });
  const auto result = input.take(14000000000LL);
  EXPECT_TRUE(result.paired);
  EXPECT_FALSE(result.available);
  EXPECT_EQ(result.diagnostic, "obstacle_generation_regressed");
}

TEST_F(ObstacleCloudInputTest, PeriodicOutputStaleCannotOverwriteTerminalSuccess) {
  auto node =
      std::make_shared<rclcpp::Node>("obstacle_cloud_input_stale_record_test");
  terrain_analysis::ObstacleCloudInput input;
  input.configure(node, true);
  auto cloud_pub = node->create_publisher<sensor_msgs::msg::PointCloud2>(
      "registered_scan_obstacles", rclcpp::SensorDataQoS());
  auto status_pub =
      node->create_publisher<sentry_interfaces::msg::ObstacleCloudStatus>(
          "obstacle_cloud_status", 10);
  const auto cloud = cloudFor(
      16000000000LL, 15500000000LL, 15000000000LL, 17500000000LL,
      9, 4, 15000000000LL);
  const auto terminal = statusFor(
      16000000000LL, 15000000000LL, 17000000000LL, 4);
  auto stale = terminal;
  stale.healthy = false;
  stale.degraded = true;
  stale.diagnostic = "output_stale";
  spinUntil(node, [&]() {
    cloud_pub->publish(cloud);
    status_pub->publish(terminal);
    status_pub->publish(stale);
    return input.ready(17000000000LL);
  });

  ASSERT_TRUE(input.ready(17000000000LL));
  const auto result = input.take(17000000000LL);
  EXPECT_TRUE(result.paired);
  EXPECT_TRUE(result.available);
  EXPECT_EQ(result.diagnostic, "ok");
  ASSERT_EQ(result.members.size(), 1U);
  EXPECT_EQ(result.members.front().origin.generation, 4U);
}

TEST_F(ObstacleCloudInputTest, LeaseAtRegisteredWatermarkFailsClosed)
{
  auto node =
      std::make_shared<rclcpp::Node>("obstacle_cloud_input_expiry_watermark_test");
  terrain_analysis::ObstacleCloudInput input;
  input.configure(node, true);
  auto cloud_pub = node->create_publisher<sensor_msgs::msg::PointCloud2>(
      "registered_scan_obstacles", rclcpp::SensorDataQoS());
  auto status_pub =
      node->create_publisher<sentry_interfaces::msg::ObstacleCloudStatus>(
          "obstacle_cloud_status", 10);
  const int64_t measurement_ns = 20000000000LL;
  const int64_t registered_watermark_ns = 20300000000LL;
  spinUntil(node, [&]() {
    cloud_pub->publish(cloudFor(
        measurement_ns, measurement_ns, measurement_ns,
        registered_watermark_ns, 3, 0, measurement_ns));
    status_pub->publish(statusFor(
        measurement_ns, measurement_ns, registered_watermark_ns));
    return input.ready(registered_watermark_ns);
  });

  ASSERT_TRUE(input.ready(registered_watermark_ns));
  const auto result = input.take(registered_watermark_ns);
  EXPECT_TRUE(result.paired);
  EXPECT_FALSE(result.available);
  EXPECT_TRUE(result.members.empty());
  EXPECT_EQ(result.diagnostic, "obstacle_expiry_invalid");
}

TEST_F(ObstacleCloudInputTest, HealthyCompleteEmptyCloudFailsClosed)
{
  auto node =
      std::make_shared<rclcpp::Node>("obstacle_cloud_input_empty_test");
  terrain_analysis::ObstacleCloudInput input;
  input.configure(node, true);
  auto cloud_pub = node->create_publisher<sensor_msgs::msg::PointCloud2>(
      "registered_scan_obstacles", rclcpp::SensorDataQoS());
  auto status_pub =
      node->create_publisher<sentry_interfaces::msg::ObstacleCloudStatus>(
          "obstacle_cloud_status", 10);
  const int64_t measurement_ns = 23000000000LL;
  const int64_t registered_ns = 23200000000LL;
  auto status = statusFor(measurement_ns, measurement_ns, registered_ns);
  status.input_points = 0;
  status.output_points = 0;
  spinUntil(node, [&]() {
    cloud_pub->publish(emptyCloudFor(measurement_ns));
    status_pub->publish(status);
    return input.ready(registered_ns);
  });

  ASSERT_TRUE(input.ready(registered_ns));
  const auto result = input.take(registered_ns);
  EXPECT_TRUE(result.paired);
  EXPECT_FALSE(result.available);
  EXPECT_TRUE(result.members.empty());
  EXPECT_EQ(result.diagnostic, "obstacle_cloud_empty");
}

TEST_F(ObstacleCloudInputTest, StatusAndCloudMustUseTheSameWatermark) {
  auto node =
      std::make_shared<rclcpp::Node>("obstacle_cloud_input_watermark_test");
  terrain_analysis::ObstacleCloudInput input;
  input.configure(node, true);
  auto cloud_pub = node->create_publisher<sensor_msgs::msg::PointCloud2>(
      "registered_scan_obstacles", rclcpp::SensorDataQoS());
  auto status_pub =
      node->create_publisher<sentry_interfaces::msg::ObstacleCloudStatus>(
          "obstacle_cloud_status", 10);
  spinUntil(node, [&]() {
    cloud_pub->publish(cloudFor(7000000000LL, 6500000000LL, 6000000000LL,
                                8500000000LL, 8, 0, 6000000000LL));
    status_pub->publish(statusFor(7000000000LL, 6000000000LL, 8000000000LL));
    return input.ready(8000000000LL);
  });

  EXPECT_TRUE(input.ready(8000000000LL));
  EXPECT_FALSE(input.ready(7000000000LL));
  EXPECT_TRUE(input.take(8000000000LL).available);
}

} // namespace
