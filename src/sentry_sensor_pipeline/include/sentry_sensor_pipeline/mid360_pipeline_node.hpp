#ifndef SENTRY_SENSOR_PIPELINE__MID360_PIPELINE_NODE_HPP_
#define SENTRY_SENSOR_PIPELINE__MID360_PIPELINE_NODE_HPP_

#include <array>
#include <cstdint>
#include <deque>
#include <memory>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "sentry_interfaces/health_state.hpp"
#include "sentry_interfaces/msg/sensor_health.hpp"
#include "sentry_sensor_pipeline/mid360_message_contract.hpp"

namespace sentry_sensor_pipeline
{
class Mid360PipelineNode : public rclcpp::Node
{
public:
  explicit Mid360PipelineNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions{});

private:
  struct StreamState
  {
    std::deque<rclcpp::Time> arrivals;
    int64_t last_stamp_ns{0};
    int64_t last_end_ns{0};
    std::string error{"尚未收到有效数据"};
    bool rejected{false};
  };
  void onCustom(livox_ros_driver2::msg::CustomMsg::ConstSharedPtr msg);
  void onCloud(sensor_msgs::msg::PointCloud2::ConstSharedPtr msg);
  void onImu(sensor_msgs::msg::Imu::ConstSharedPtr msg);
  void onHealthTick();
  bool accept(MeasurementCheck check, size_t stream, const rclcpp::Time & now);
  void pruneWindow(StreamState & stream, const rclcpp::Time & now);
  void observeClock(const rclcpp::Time & now);

  Mid360InputContract contract_;
  std::string output_imu_frame_;
  bool require_custom_msg_;
  double min_cloud_hz_;
  double min_imu_hz_;
  double window_s_;
  std::array<StreamState, 3> streams_;
  int64_t last_clock_time_ns_{0};
  bool has_clock_sample_{false};
  rclcpp::Subscription<livox_ros_driver2::msg::CustomMsg>::SharedPtr custom_sub_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
  rclcpp::Publisher<livox_ros_driver2::msg::CustomMsg>::SharedPtr custom_pub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_pub_;
  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_pub_;
  rclcpp::Publisher<sentry_interfaces::msg::SensorHealth>::SharedPtr health_pub_;
  rclcpp::Publisher<sentry_interfaces::msg::HealthState>::SharedPtr health_state_pub_;
  rclcpp::TimerBase::SharedPtr health_timer_;
};
}  // namespace sentry_sensor_pipeline
#endif  // SENTRY_SENSOR_PIPELINE__MID360_PIPELINE_NODE_HPP_
