#ifndef SENTRY_SENSOR_PIPELINE__MID360_MOCK_PIPELINE_HPP_
#define SENTRY_SENSOR_PIPELINE__MID360_MOCK_PIPELINE_HPP_

#include <cstdint>
#include <string>

#include "sensor_msgs/msg/laser_scan.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "sentry_interfaces/msg/sensor_health.hpp"
#include "std_msgs/msg/header.hpp"

namespace sentry_sensor_pipeline
{

struct Mid360Contract
{
  std::string input_topic{"mid360/points_raw"};
  std::string output_cloud_topic{"sentry_sensor_pipeline/mid360/points"};
  std::string output_scan_topic{"sentry_sensor_pipeline/mid360/scan"};
  std::string health_topic{"sentry_sensor_pipeline/mid360/health"};
  std::string sensor_frame{"mid360_frame"};
  std::string standardized_frame{"big_yaw_link"};
  double stale_timeout_s{0.2};
  double timestamp_tolerance_s{0.05};
};

struct Mid360MockInput
{
  bool has_sample{false};
  bool has_extrinsics{false};
  bool timestamp_anomaly{false};
  std_msgs::msg::Header header;
  std::uint32_t width{0};
  std::uint32_t height{1};
  double age_s{0.0};
};

struct Mid360MockOutput
{
  sensor_msgs::msg::PointCloud2 cloud;
  sensor_msgs::msg::LaserScan scan;
  sentry_interfaces::msg::SensorHealth health;
};

Mid360MockOutput normalizeMid360Sample(
  const Mid360MockInput & input, const Mid360Contract & contract = Mid360Contract{});

}  // namespace sentry_sensor_pipeline

#endif  // SENTRY_SENSOR_PIPELINE__MID360_MOCK_PIPELINE_HPP_
