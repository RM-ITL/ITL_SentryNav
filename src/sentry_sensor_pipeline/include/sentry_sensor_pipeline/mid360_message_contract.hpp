#ifndef SENTRY_SENSOR_PIPELINE__MID360_MESSAGE_CONTRACT_HPP_
#define SENTRY_SENSOR_PIPELINE__MID360_MESSAGE_CONTRACT_HPP_

#include <string>

#include "sensor_msgs/msg/imu.hpp"

namespace sentry_sensor_pipeline
{

/// 保留 Mid360 IMU 的时间戳和测量值，只修正驱动错误的 frame 标签。
sensor_msgs::msg::Imu normalizeMid360ImuFrame(
  const sensor_msgs::msg::Imu & input, const std::string & imu_frame);

}  // namespace sentry_sensor_pipeline

#endif  // SENTRY_SENSOR_PIPELINE__MID360_MESSAGE_CONTRACT_HPP_
