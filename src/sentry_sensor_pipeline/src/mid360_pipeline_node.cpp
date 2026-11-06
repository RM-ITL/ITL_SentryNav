#include "sentry_sensor_pipeline/mid360_pipeline_node.hpp"

#include <rcl_interfaces/msg/parameter_descriptor.hpp>

#include <chrono>
#include <cmath>
#include <stdexcept>

namespace sentry_sensor_pipeline
{
Mid360PipelineNode::Mid360PipelineNode(const rclcpp::NodeOptions & options)
: rclcpp::Node("mid360_pipeline_node", options)
{
  const auto input_custom = declare_parameter<std::string>("input_custom_topic", "/livox/lidar");
  const auto input_cloud = declare_parameter<std::string>("input_cloud_topic", "/livox/lidar/pointcloud");
  const auto input_imu = declare_parameter<std::string>("input_imu_topic", "/livox/imu");
  const auto output_custom = declare_parameter<std::string>("output_custom_topic", "/sensor/mid360/lidar");
  const auto output_cloud = declare_parameter<std::string>("output_cloud_topic", "/sensor/mid360/cloud");
  const auto output_imu = declare_parameter<std::string>("output_imu_topic", "/sensor/mid360/imu");
  const auto output_health = declare_parameter<std::string>("output_health_topic", "/sensor/mid360/health");
  output_imu_frame_ = declare_parameter<std::string>("output_imu_frame", "mid360_imu_frame");
  contract_.cloud_frame = declare_parameter<std::string>("input_cloud_frame", "mid360_frame");
  contract_.imu_frame = declare_parameter<std::string>("input_imu_frame", "livox_frame");
  require_custom_msg_ = declare_parameter<bool>("require_custom_msg", true);
  // 测量年龄/频率/窗口为构造期只读：冷启动（launch / 参数文件覆盖）照常生效，
  // 运行 set 明确拒绝，避免"服务表改成功但缓存没变"的假接口。
  rcl_interfaces::msg::ParameterDescriptor read_only_descriptor;
  read_only_descriptor.read_only = true;
  read_only_descriptor.description = "Read once at construction; restart the node to change it.";
  contract_.max_age_s = declare_parameter<double>("max_measurement_age_s", 0.5, read_only_descriptor);
  contract_.max_future_s = declare_parameter<double>("max_future_s", 0.05, read_only_descriptor);
  contract_.max_scan_span_s = declare_parameter<double>("max_scan_span_s", 0.2, read_only_descriptor);
  const double expected_cloud_hz = declare_parameter<double>("expected_cloud_hz", 10.0, read_only_descriptor);
  const double expected_imu_hz = declare_parameter<double>("expected_imu_hz", 200.0, read_only_descriptor);
  min_cloud_hz_ = declare_parameter<double>("min_cloud_hz", 5.0, read_only_descriptor);
  min_imu_hz_ = declare_parameter<double>("min_imu_hz", 100.0, read_only_descriptor);
  window_s_ = declare_parameter<double>("window_s", 1.0, read_only_descriptor);
  const double health_publish_hz = declare_parameter<double>("health_publish_hz", 10.0, read_only_descriptor);
  for (const double value : {expected_cloud_hz, expected_imu_hz, min_cloud_hz_, min_imu_hz_,
    window_s_, health_publish_hz, contract_.max_scan_span_s})
  {
    if (!std::isfinite(value) || value <= 0.0) {
      throw std::invalid_argument("频率、窗口与测量时间预算必须为有限正数");
    }
  }
  for (const double value : {contract_.max_age_s, contract_.max_future_s}) {
    if (!std::isfinite(value) || value < 0.0) {
      throw std::invalid_argument("测量年龄与未来容差必须有限且非负");
    }
  }
  const double period_ns = 1e9 / health_publish_hz;
  if (min_cloud_hz_ > expected_cloud_hz || min_imu_hz_ > expected_imu_hz ||
    !std::isfinite(period_ns) || period_ns < 1.0 || period_ns >= std::ldexp(1.0, 63))
  {
    throw std::invalid_argument("最低频率不能超过预期频率，健康发布周期必须可表示为正 int64 纳秒");
  }
  for (const auto & text : {input_custom, input_cloud, input_imu, output_custom, output_cloud,
    output_imu, output_health, output_imu_frame_, contract_.cloud_frame, contract_.imu_frame})
  {
    if (text.empty()) {throw std::invalid_argument("话题和 frame 参数不能留空");}
  }
  if (input_custom == output_custom || input_cloud == output_cloud || input_imu == output_imu) {
    throw std::invalid_argument("输入和输出话题不能相同，否则会形成回路");
  }

  const auto sensor_qos = rclcpp::SensorDataQoS();
  if (require_custom_msg_) {
    custom_sub_ = create_subscription<livox_ros_driver2::msg::CustomMsg>(
      input_custom, sensor_qos, std::bind(&Mid360PipelineNode::onCustom, this, std::placeholders::_1));
    custom_pub_ = create_publisher<livox_ros_driver2::msg::CustomMsg>(output_custom, sensor_qos);
  }
  cloud_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
    input_cloud, sensor_qos, std::bind(&Mid360PipelineNode::onCloud, this, std::placeholders::_1));
  imu_sub_ = create_subscription<sensor_msgs::msg::Imu>(
    input_imu, sensor_qos, std::bind(&Mid360PipelineNode::onImu, this, std::placeholders::_1));
  cloud_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>(output_cloud, sensor_qos);
  imu_pub_ = create_publisher<sensor_msgs::msg::Imu>(output_imu, sensor_qos);
  health_pub_ = create_publisher<sentry_interfaces::msg::SensorHealth>(output_health, rclcpp::QoS(10).reliable());
  health_state_pub_ = create_publisher<sentry_interfaces::msg::HealthState>(
    std::string(health_pub_->get_topic_name()) + "/state", rclcpp::QoS(10).reliable());
  health_timer_ = create_wall_timer(
    std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::duration<double>(1.0 / health_publish_hz)),
    std::bind(&Mid360PipelineNode::onHealthTick, this));
  RCLCPP_INFO(get_logger(), "Mid360 输入校验已启动；CustomMsg 保护=%s，IMU 只规范化 frame",
    require_custom_msg_ ? "启用" : "未使用（PointCloud2 输入模式）");
}

void Mid360PipelineNode::pruneWindow(StreamState & stream, const rclcpp::Time & now)
{
  while (!stream.arrivals.empty() && (now - stream.arrivals.front()).seconds() > window_s_) {
    stream.arrivals.pop_front();
  }
}

bool Mid360PipelineNode::accept(MeasurementCheck check, size_t index, const rclcpp::Time & now)
{
  auto & stream = streams_.at(index);
  if (check.valid() && (check.stamp_ns <= stream.last_stamp_ns || check.end_ns <= stream.last_end_ns)) {
    check.error = "测量时间冻结或回退";
  }
  if (!check.valid()) {
    // 无效消息不能刷新有效时间基线或累积健康频率。
    stream.error = check.error;
    stream.rejected = true;
    stream.arrivals.clear();
    return false;
  }
  stream.last_stamp_ns = check.stamp_ns;
  stream.last_end_ns = check.end_ns;
  stream.error.clear();
  stream.rejected = false;
  stream.arrivals.push_back(now);
  pruneWindow(stream, now);
  return true;
}

void Mid360PipelineNode::onCustom(livox_ros_driver2::msg::CustomMsg::ConstSharedPtr msg)
{
  const auto now = this->now();
  observeClock(now);
  if (accept(validateMid360Custom(*msg, now.nanoseconds(), contract_), 0, now)) {
    custom_pub_->publish(*msg);
  }
}

void Mid360PipelineNode::onCloud(sensor_msgs::msg::PointCloud2::ConstSharedPtr msg)
{
  const auto now = this->now();
  observeClock(now);
  if (accept(validateMid360Cloud(*msg, now.nanoseconds(), contract_), 1, now)) {
    cloud_pub_->publish(*msg);
  }
}

void Mid360PipelineNode::onImu(sensor_msgs::msg::Imu::ConstSharedPtr msg)
{
  const auto now = this->now();
  observeClock(now);
  if (accept(validateMid360Imu(*msg, now.nanoseconds(), contract_), 2, now)) {
    imu_pub_->publish(normalizeMid360ImuFrame(*msg, output_imu_frame_));
  }
}

void Mid360PipelineNode::onHealthTick()
{
  const auto now = this->now();
  observeClock(now);
  const std::array<const char *, 3> names{"CustomMsg", "PointCloud2", "IMU"};
  std::string reason;
  using State = sentry_interfaces::msg::HealthState;
  uint32_t flags = 0;
  for (size_t i = require_custom_msg_ ? 0 : 1; i < streams_.size(); ++i) {
    auto & stream = streams_[i];
    pruneWindow(stream, now);
    const double hz = static_cast<double>(stream.arrivals.size()) / window_s_;
    const double age = static_cast<double>(now.nanoseconds() - stream.last_end_ns) * 1e-9;
    std::string error = stream.error;
    if (stream.last_end_ns == 0) {flags |= State::INPUT_UNAVAILABLE;}
    if (stream.rejected) {flags |= State::INPUT_INVALID;}
    if (error.empty() && (age > contract_.max_age_s || age < -contract_.max_future_s)) {
      error = "测量已过期或超前";
      flags |= State::INPUT_STALE;
    }
    if (error.empty() && hz < (i == 2 ? min_imu_hz_ : min_cloud_hz_)) {
      error = "有效消息频率低于阈值";
      flags |= State::INPUT_STALE;
    }
    if (!error.empty()) {
      if (!reason.empty()) {reason += "; ";}
      reason += std::string(names[i]) + ":" + error;
    }
  }
  sentry_interfaces::msg::SensorHealth health;
  health.header.stamp = now;
  health.sensor_name = "mid360";
  health.healthy = reason.empty();
  health.degraded = !health.healthy;
  health.diagnostic = reason.empty() ? "Mid360 输入语义、测量时间与有效频率正常" : reason;
  health_pub_->publish(health);
  health_state_pub_->publish(sentry_interfaces::makeHealthState(
    health.header, State::COMPONENT_SENSOR, health.healthy, health.degraded, flags, health.diagnostic));
}

void Mid360PipelineNode::observeClock(const rclcpp::Time & now)
{
  if (has_clock_sample_ && now.nanoseconds() < last_clock_time_ns_) {
    RCLCPP_WARN(get_logger(), "ROS 时钟回拨，清空有效窗口，等待新的测量序列");
    streams_ = {};
  }
  last_clock_time_ns_ = now.nanoseconds();
  has_clock_sample_ = true;
}
}  // namespace sentry_sensor_pipeline
