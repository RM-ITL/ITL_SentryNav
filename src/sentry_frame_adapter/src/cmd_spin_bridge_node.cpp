#include "sentry_frame_adapter/cmd_spin_bridge_node.hpp"

#include <chrono>

#include "sentry_frame_adapter/twist_transform.hpp"

namespace sentry_frame_adapter
{

CmdSpinBridgeNode::CmdSpinBridgeNode(const rclcpp::NodeOptions & options)
: Node("cmd_spin_bridge", options), last_input_time_(0, 0, RCL_ROS_TIME)
{
  input_topic_ = declare_parameter<std::string>("input_topic", "cmd_spin_legacy");
  output_topic_ = declare_parameter<std::string>("output_topic", "cmd_spin");
  input_timeout_s_ = declare_parameter<double>("input_timeout_s", 1.0);
  const double publish_rate_hz = declare_parameter<double>("publish_rate_hz", 20.0);

  last_input_time_ = rclcpp::Time(0, 0, get_clock()->get_clock_type());

  spin_pub_ = create_publisher<std_msgs::msg::Float64>(output_topic_, 10);
  legacy_sub_ = create_subscription<example_interfaces::msg::Float32>(
    input_topic_, 10,
    [this](example_interfaces::msg::Float32::ConstSharedPtr msg) { onLegacySpin(msg); });

  const auto period = std::chrono::duration<double>(1.0 / publish_rate_hz);
  timer_ = create_wall_timer(
    std::chrono::duration_cast<std::chrono::nanoseconds>(period), [this]() { onTick(); });

  RCLCPP_INFO(
    get_logger(),
    "cmd_spin_bridge started: %s (example_interfaces/Float32) -> %s (std_msgs/Float64), "
    "republish=%.1f Hz, input_timeout=%.2f s",
    input_topic_.c_str(), output_topic_.c_str(), publish_rate_hz, input_timeout_s_);
}

void CmdSpinBridgeNode::onLegacySpin(example_interfaces::msg::Float32::ConstSharedPtr msg)
{
  latest_spin_rad_s_ = static_cast<double>(msg->data);
  last_input_time_ = now();
  received_any_ = true;
}

void CmdSpinBridgeNode::onTick()
{
  // 输入 stale 时明确发 0，而不是保持最后一次自旋命令：决策节点崩溃或掉线
  // 不应该让底盘无限自旋。cmd_vel_adapter 侧还有一层 spin_timeout 兜底。
  const bool fresh = received_any_ && last_input_time_.nanoseconds() > 0 &&
                     (now() - last_input_time_).seconds() <= input_timeout_s_;

  if (received_any_ && !fresh) {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 2000, "legacy %s stale for > %.2f s; publishing zero spin",
      input_topic_.c_str(), input_timeout_s_);
  }

  std_msgs::msg::Float64 out;
  out.data = makeBridgedSpin(latest_spin_rad_s_, received_any_, fresh);
  spin_pub_->publish(out);
}

}  // namespace sentry_frame_adapter
