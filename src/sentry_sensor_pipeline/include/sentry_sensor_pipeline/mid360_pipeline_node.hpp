#ifndef SENTRY_SENSOR_PIPELINE__MID360_PIPELINE_NODE_HPP_
#define SENTRY_SENSOR_PIPELINE__MID360_PIPELINE_NODE_HPP_

#include <cstdint>
#include <deque>
#include <memory>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "sentry_interfaces/msg/sensor_health.hpp"

namespace sentry_sensor_pipeline
{

class Mid360PipelineNode : public rclcpp::Node
{
public:
  explicit Mid360PipelineNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions{});

private:
  void onCloud(sensor_msgs::msg::PointCloud2::ConstSharedPtr msg);
  void onImu(sensor_msgs::msg::Imu::ConstSharedPtr msg);
  void onHealthTick();

  void pruneWindow(std::deque<rclcpp::Time> & window, const rclcpp::Time & now);
  void observeClock(const rclcpp::Time & now);

  std::string input_cloud_topic_;
  std::string input_imu_topic_;
  std::string output_cloud_topic_;
  std::string output_imu_topic_;
  std::string output_health_topic_;
  std::string output_imu_frame_;

  double expected_cloud_hz_;
  double expected_imu_hz_;
  double min_cloud_hz_;
  double min_imu_hz_;
  double window_s_;
  double health_publish_hz_;

  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_pub_;
  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_pub_;
  rclcpp::Publisher<sentry_interfaces::msg::SensorHealth>::SharedPtr health_pub_;

  rclcpp::TimerBase::SharedPtr health_timer_;

  std::deque<rclcpp::Time> cloud_arrivals_;
  std::deque<rclcpp::Time> imu_arrivals_;
  rclcpp::Time last_cloud_stamp_;
  rclcpp::Time last_imu_stamp_;
  bool received_any_cloud_;
  bool received_any_imu_;
  int64_t last_clock_time_ns_{0};
  bool has_clock_sample_{false};
};

}  // namespace sentry_sensor_pipeline

#endif  // SENTRY_SENSOR_PIPELINE__MID360_PIPELINE_NODE_HPP_
