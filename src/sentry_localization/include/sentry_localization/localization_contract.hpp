#ifndef SENTRY_LOCALIZATION__LOCALIZATION_CONTRACT_HPP_
#define SENTRY_LOCALIZATION__LOCALIZATION_CONTRACT_HPP_

#include <string>

#include "sentry_interfaces/msg/sensor_health.hpp"
#include "std_msgs/msg/header.hpp"

namespace sentry_localization
{

struct LocalizationContract
{
  std::string mid360_cloud_topic{"sentry_sensor_pipeline/mid360/points"};
  std::string mid360_health_topic{"sentry_sensor_pipeline/mid360/health"};
  std::string localization_health_topic{"sentry_localization/health"};
  std::string global_frame{"map"};
  std::string odom_frame{"odom"};
  std::string base_frame{"fake_yaw_base"};
  std::string lidar_frame{"mid360_frame"};
  std::string lidar_mount_frame{"big_yaw_link"};
};

struct LocalizationInput
{
  bool has_mid360_cloud{false};
  bool has_map{false};
  bool has_initial_pose{false};
  bool has_mid360_extrinsics{false};
  bool has_odom_base_contract{false};
  sentry_interfaces::msg::SensorHealth mid360_health;
  std_msgs::msg::Header header;
};

struct LocalizationOutput
{
  bool owns_map_to_odom{true};
  bool accepts_relocalization{true};
  sentry_interfaces::msg::SensorHealth health;
};

LocalizationOutput evaluateLocalizationContract(
  const LocalizationInput & input, const LocalizationContract & contract = LocalizationContract{});

}  // namespace sentry_localization

#endif  // SENTRY_LOCALIZATION__LOCALIZATION_CONTRACT_HPP_
