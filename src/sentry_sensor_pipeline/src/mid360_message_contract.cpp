#include "sentry_sensor_pipeline/mid360_message_contract.hpp"

namespace sentry_sensor_pipeline
{

sensor_msgs::msg::Imu normalizeMid360ImuFrame(
  const sensor_msgs::msg::Imu & input, const std::string & imu_frame)
{
  auto output = input;
  output.header.frame_id = imu_frame;
  return output;
}

}  // namespace sentry_sensor_pipeline
