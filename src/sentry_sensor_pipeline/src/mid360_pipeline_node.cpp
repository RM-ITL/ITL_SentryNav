#include "sentry_sensor_pipeline/mid360_pipeline_node.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <stdexcept>

#include "sentry_sensor_pipeline/mid360_message_contract.hpp"

namespace sentry_sensor_pipeline
{

using std::chrono_literals::operator""ms;

namespace
{
constexpr const char * kSensorName = "mid360";
}

Mid360PipelineNode::Mid360PipelineNode(const rclcpp::NodeOptions & options)
: rclcpp::Node("mid360_pipeline_node", options),
  last_cloud_stamp_(0, 0, RCL_ROS_TIME),
  last_imu_stamp_(0, 0, RCL_ROS_TIME),
  received_any_cloud_(false),
  received_any_imu_(false)
{
  input_cloud_topic_ =
    declare_parameter<std::string>("input_cloud_topic", "/livox/lidar/pointcloud");
  input_imu_topic_ = declare_parameter<std::string>("input_imu_topic", "/livox/imu");
  output_cloud_topic_ =
    declare_parameter<std::string>("output_cloud_topic", "/sensor/mid360/cloud");
  output_imu_topic_ = declare_parameter<std::string>("output_imu_topic", "/sensor/mid360/imu");
  output_health_topic_ =
    declare_parameter<std::string>("output_health_topic", "/sensor/mid360/health");
  output_imu_frame_ = declare_parameter<std::string>("output_imu_frame", "mid360_imu_frame");

  expected_cloud_hz_ = declare_parameter<double>("expected_cloud_hz", 10.0);
  expected_imu_hz_ = declare_parameter<double>("expected_imu_hz", 200.0);
  min_cloud_hz_ = declare_parameter<double>("min_cloud_hz", 5.0);
  min_imu_hz_ = declare_parameter<double>("min_imu_hz", 100.0);
  window_s_ = declare_parameter<double>("window_s", 1.0);
  health_publish_hz_ = declare_parameter<double>("health_publish_hz", 10.0);
  if (!std::isfinite(window_s_) || window_s_ <= 0.0) {
    throw std::invalid_argument("window_s 必须是有限且 > 0 的数");
  }
  if (!std::isfinite(health_publish_hz_) || health_publish_hz_ <= 0.0) {
    throw std::invalid_argument("health_publish_hz 必须是有限且 > 0 的数");
  }

  const auto sensor_qos = rclcpp::SensorDataQoS();
  const auto reliable_qos = rclcpp::QoS(10).reliable();

  cloud_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
    input_cloud_topic_, sensor_qos,
    std::bind(&Mid360PipelineNode::onCloud, this, std::placeholders::_1));
  imu_sub_ = create_subscription<sensor_msgs::msg::Imu>(
    input_imu_topic_, sensor_qos,
    std::bind(&Mid360PipelineNode::onImu, this, std::placeholders::_1));

  cloud_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>(output_cloud_topic_, sensor_qos);
  imu_pub_ = create_publisher<sensor_msgs::msg::Imu>(output_imu_topic_, sensor_qos);
  health_pub_ =
    create_publisher<sentry_interfaces::msg::SensorHealth>(output_health_topic_, reliable_qos);

  const auto health_period = std::chrono::duration<double>(1.0 / health_publish_hz_);
  health_timer_ = create_wall_timer(
    std::chrono::duration_cast<std::chrono::nanoseconds>(health_period),
    std::bind(&Mid360PipelineNode::onHealthTick, this));

  RCLCPP_INFO(get_logger(), "mid360_pipeline_node started.");
  RCLCPP_INFO(
    get_logger(), "  in:  %s, %s", input_cloud_topic_.c_str(), input_imu_topic_.c_str());
  RCLCPP_INFO(
    get_logger(), "  out: %s, %s [%s], %s", output_cloud_topic_.c_str(),
    output_imu_topic_.c_str(), output_imu_frame_.c_str(), output_health_topic_.c_str());
}

void Mid360PipelineNode::pruneWindow(std::deque<rclcpp::Time> & window, const rclcpp::Time & now)
{
  const rclcpp::Duration window_dur = rclcpp::Duration::from_seconds(window_s_);
  while (!window.empty() && (now - window.front()) > window_dur) {
    window.pop_front();
  }
}

void Mid360PipelineNode::onCloud(sensor_msgs::msg::PointCloud2::ConstSharedPtr msg)
{
  const auto now = this->now();
  observeClock(now);
  cloud_arrivals_.push_back(now);
  pruneWindow(cloud_arrivals_, now);
  last_cloud_stamp_ = rclcpp::Time(msg->header.stamp, RCL_ROS_TIME);
  received_any_cloud_ = true;
  cloud_pub_->publish(*msg);
}

void Mid360PipelineNode::onImu(sensor_msgs::msg::Imu::ConstSharedPtr msg)
{
  const auto now = this->now();
  observeClock(now);
  imu_arrivals_.push_back(now);
  pruneWindow(imu_arrivals_, now);
  last_imu_stamp_ = rclcpp::Time(msg->header.stamp, RCL_ROS_TIME);
  received_any_imu_ = true;
  imu_pub_->publish(normalizeMid360ImuFrame(*msg, output_imu_frame_));
}

void Mid360PipelineNode::onHealthTick()
{
  const auto now = this->now();
  observeClock(now);
  pruneWindow(cloud_arrivals_, now);
  pruneWindow(imu_arrivals_, now);

  const double cloud_hz = static_cast<double>(cloud_arrivals_.size()) / window_s_;
  const double imu_hz = static_cast<double>(imu_arrivals_.size()) / window_s_;

  sentry_interfaces::msg::SensorHealth health;
  health.header.stamp = now;
  health.sensor_name = kSensorName;

  std::string reason;
  if (!received_any_cloud_) {
    reason = "no cloud received yet";
  } else if (cloud_hz < min_cloud_hz_) {
    reason = "cloud hz below threshold";
  } else if (!received_any_imu_) {
    reason = "no imu received yet";
  } else if (imu_hz < min_imu_hz_) {
    reason = "imu hz below threshold";
  }

  health.healthy = reason.empty();
  health.degraded = !reason.empty();
  if (reason.empty()) {
    health.diagnostic = "mid360 streams ok (cloud=" + std::to_string(static_cast<int>(cloud_hz)) +
                        "hz, imu=" + std::to_string(static_cast<int>(imu_hz)) + "hz)";
  } else {
    health.diagnostic = reason;
  }
  health_pub_->publish(health);
}

void Mid360PipelineNode::observeClock(const rclcpp::Time & now)
{
  if (has_clock_sample_ && now.nanoseconds() < last_clock_time_ns_) {
    RCLCPP_WARN(get_logger(), "检测到 ROS 时钟回拨，清空 Mid360 频率窗口并等待新数据");
    cloud_arrivals_.clear();
    imu_arrivals_.clear();
    received_any_cloud_ = false;
    received_any_imu_ = false;
    last_cloud_stamp_ = rclcpp::Time(0, 0, RCL_ROS_TIME);
    last_imu_stamp_ = rclcpp::Time(0, 0, RCL_ROS_TIME);
  }
  last_clock_time_ns_ = now.nanoseconds();
  has_clock_sample_ = true;
}

}  // namespace sentry_sensor_pipeline
