#ifndef SENTRY_SENSOR_PIPELINE__MID360_MESSAGE_CONTRACT_HPP_
#define SENTRY_SENSOR_PIPELINE__MID360_MESSAGE_CONTRACT_HPP_

#include <string>
#include <cstdint>

#include "livox_ros_driver2/msg/custom_msg.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"

namespace sentry_sensor_pipeline
{

/// 保留 Mid360 IMU 的时间戳和测量值，只修正驱动错误的 frame 标签。
sensor_msgs::msg::Imu normalizeMid360ImuFrame(
  const sensor_msgs::msg::Imu & input, const std::string & imu_frame);

struct Mid360InputContract
{
  std::string cloud_frame{"mid360_frame"};
  std::string imu_frame{"livox_frame"};
  double max_age_s{0.5};
  double max_future_s{0.05};
  double max_scan_span_s{0.2};
};

struct MeasurementCheck
{
  int64_t stamp_ns{0};
  int64_t end_ns{0};
  std::string error;
  bool valid() const {return error.empty();}
};

MeasurementCheck validateMid360Custom(
  const livox_ros_driver2::msg::CustomMsg & msg, int64_t now_ns, const Mid360InputContract & contract);
MeasurementCheck validateMid360Cloud(
  const sensor_msgs::msg::PointCloud2 & msg, int64_t now_ns, const Mid360InputContract & contract);
MeasurementCheck validateMid360Imu(
  const sensor_msgs::msg::Imu & msg, int64_t now_ns, const Mid360InputContract & contract);

}  // namespace sentry_sensor_pipeline

#endif  // SENTRY_SENSOR_PIPELINE__MID360_MESSAGE_CONTRACT_HPP_
