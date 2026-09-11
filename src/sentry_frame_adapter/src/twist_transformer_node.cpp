#include "sentry_frame_adapter/twist_transformer_node.hpp"

#include <chrono>
#include <cmath>
#include <cstddef>
#include <stdexcept>

#include "sentry_frame_adapter/twist_transform.hpp"

namespace sentry_frame_adapter
{
namespace
{
bool isFresh(const rclcpp::Time & stamp, const rclcpp::Time & now, double timeout_s)
{
  return stamp.nanoseconds() > 0 && isFreshAge((now - stamp).seconds(), timeout_s);
}
}  // namespace

TwistTransformerNode::TwistTransformerNode(const rclcpp::NodeOptions & options)
: Node("twist_transformer_node", options)
{
  joint_name_ = declare_parameter<std::string>("joint_name", "big_yaw_joint");
  source_frame_ = declare_parameter<std::string>("source_frame", "fake_yaw_base");
  target_frame_ = declare_parameter<std::string>("target_frame", "big_yaw_link");
  joint_state_timeout_s_ = declare_parameter<double>("joint_state_timeout_s", 0.2);
  controller_timeout_s_ = declare_parameter<double>("controller_timeout_s", 0.5);
  cmd_vel_timeout_s_ = declare_parameter<double>("cmd_vel_timeout_s", 0.2);
  spin_timeout_s_ = declare_parameter<double>("spin_timeout_s", 0.2);
  const double publish_rate_hz = declare_parameter<double>("publish_rate_hz", 50.0);
  if (
    !std::isfinite(joint_state_timeout_s_) || joint_state_timeout_s_ < 0.0 ||
    !std::isfinite(controller_timeout_s_) || controller_timeout_s_ < 0.0 ||
    !std::isfinite(cmd_vel_timeout_s_) || cmd_vel_timeout_s_ < 0.0 ||
    !std::isfinite(spin_timeout_s_) || spin_timeout_s_ < 0.0)
  {
    throw std::invalid_argument("twist_transformer timeout 必须是有限且 >= 0 的数");
  }
  if (!std::isfinite(publish_rate_hz) || publish_rate_hz <= 0.0) {
    throw std::invalid_argument("publish_rate_hz 必须是有限且 > 0 的数");
  }

  cmd_vel_pub_ = create_publisher<geometry_msgs::msg::Twist>("cmd_vel", 10);
  status_pub_ = create_publisher<sentry_interfaces::msg::TfContractStatus>("sentry_frame_adapter/status", 10);

  cmd_vel_sub_ = create_subscription<geometry_msgs::msg::Twist>(
    "cmd_vel_nav2_result", 10,
    [this](const geometry_msgs::msg::Twist::SharedPtr msg) { cmdVelCallback(msg); });
  cmd_spin_sub_ = create_subscription<std_msgs::msg::Float64>(
    "cmd_spin", 10, [this](const std_msgs::msg::Float64::SharedPtr msg) { cmdSpinCallback(msg); });
  joint_state_sub_ = create_subscription<sensor_msgs::msg::JointState>(
    "serial/gimbal_joint_state", 10,
    [this](const sensor_msgs::msg::JointState::SharedPtr msg) { jointStateCallback(msg); });
  local_plan_sub_ = create_subscription<nav_msgs::msg::Path>(
    "local_plan", 10, [this](const nav_msgs::msg::Path::SharedPtr msg) { localPlanCallback(msg); });

  const auto period = std::chrono::duration<double>(1.0 / publish_rate_hz);
  timer_ = create_wall_timer(
    std::chrono::duration_cast<std::chrono::nanoseconds>(period),
    [this]() { publishCurrentCommand(); });
}

void TwistTransformerNode::cmdVelCallback(const geometry_msgs::msg::Twist::SharedPtr msg)
{
  latest_cmd_vel_ = *msg;
  last_cmd_vel_time_ = now();
  publishCurrentCommand();
}

void TwistTransformerNode::cmdSpinCallback(const std_msgs::msg::Float64::SharedPtr msg)
{
  cmd_spin_rad_s_ = msg->data;
  last_cmd_spin_time_ = now();
  publishCurrentCommand();
}

void TwistTransformerNode::jointStateCallback(const sensor_msgs::msg::JointState::SharedPtr msg)
{
  if (updateYawFromJointState(*msg)) {
    last_joint_state_time_ = now();
    publishCurrentCommand();
  }
}

void TwistTransformerNode::localPlanCallback(const nav_msgs::msg::Path::SharedPtr /*msg*/)
{
  last_controller_time_ = now();
  publishCurrentCommand();
}

bool TwistTransformerNode::updateYawFromJointState(const sensor_msgs::msg::JointState & msg)
{
  for (std::size_t index = 0; index < msg.name.size(); ++index) {
    if (msg.name[index] == joint_name_ && index < msg.position.size()) {
      yaw_rad_ = msg.position[index];
      return true;
    }
  }

  if (!msg.position.empty()) {
    yaw_rad_ = msg.position.front();
    return true;
  }

  return false;
}

void TwistTransformerNode::publishCurrentCommand()
{
  const auto stamp_now = now();
  const bool joint_fresh = isFresh(last_joint_state_time_, stamp_now, joint_state_timeout_s_);
  const bool controller_fresh = isFresh(last_controller_time_, stamp_now, controller_timeout_s_);
  const bool cmd_vel_fresh = isFresh(last_cmd_vel_time_, stamp_now, cmd_vel_timeout_s_);
  const bool spin_fresh = isFresh(last_cmd_spin_time_, stamp_now, spin_timeout_s_);

  AdapterInputState state;
  state.has_fresh_joint_state = joint_fresh;
  state.has_fresh_controller_signal = controller_fresh;
  state.yaw = yaw_rad_;
  state.cmd_spin = spin_fresh ? cmd_spin_rad_s_ : 0.0;

  const auto input = cmd_vel_fresh ? latest_cmd_vel_ : zeroTwist();
  cmd_vel_pub_->publish(makeAdapterOutput(input, state));
  publishStatus(joint_fresh, controller_fresh);
}

void TwistTransformerNode::publishStatus(bool joint_fresh, bool controller_fresh)
{
  sentry_interfaces::msg::TfContractStatus status;
  status.header.stamp = now();
  status.source_frame = source_frame_;
  status.target_frame = target_frame_;
  status.healthy = joint_fresh && controller_fresh;
  status.missing = !joint_fresh || !controller_fresh;
  status.duplicate = false;
  status.stale = !joint_fresh || !controller_fresh;
  if (status.healthy) {
    status.diagnostic = "fresh";
  } else if (!joint_fresh) {
    status.diagnostic = "joint_state_degraded";
  } else {
    status.diagnostic = "controller_inactive";
  }
  status_pub_->publish(status);
}

}  // namespace sentry_frame_adapter
