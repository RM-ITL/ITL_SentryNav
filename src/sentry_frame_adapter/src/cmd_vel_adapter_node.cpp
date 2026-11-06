#include "sentry_frame_adapter/cmd_vel_adapter_node.hpp"

#include <chrono>
#include <cmath>
#include <stdexcept>

#include "sentry_frame_adapter/twist_transform.hpp"
#include "tf2/LinearMath/Matrix3x3.h"
#include "tf2/LinearMath/Quaternion.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

namespace sentry_frame_adapter
{
namespace
{

bool isFresh(const rclcpp::Time & stamp, const rclcpp::Time & now, double timeout_s)
{
  return stamp.nanoseconds() > 0 && isFreshAge((now - stamp).seconds(), timeout_s);
}

}  // namespace

CmdVelAdapterNode::CmdVelAdapterNode(const rclcpp::NodeOptions & options)
: Node("cmd_vel_adapter_node", options)
{
  rcl_interfaces::msg::ParameterDescriptor startup_descriptor;
  startup_descriptor.read_only = true;
  startup_descriptor.description = "Read once at construction; restart the node to change it.";
  source_frame_ = declare_parameter<std::string>("source_frame", "fake_yaw_base", startup_descriptor);
  target_frame_ = declare_parameter<std::string>("target_frame", "big_yaw_link", startup_descriptor);
  cmd_vel_timeout_s_ = declare_parameter<double>("cmd_vel_timeout_s", 0.5, startup_descriptor);
  spin_timeout_s_ = declare_parameter<double>("spin_timeout_s", 0.2, startup_descriptor);
  tf_timeout_s_ = declare_parameter<double>("tf_timeout_s", 0.5, startup_descriptor);
  const double publish_rate_hz = declare_parameter<double>("publish_rate_hz", 50.0, startup_descriptor);
  if (
    !std::isfinite(cmd_vel_timeout_s_) || cmd_vel_timeout_s_ < 0.0 ||
    !std::isfinite(spin_timeout_s_) || spin_timeout_s_ < 0.0 ||
    !std::isfinite(tf_timeout_s_) || tf_timeout_s_ < 0.0)
  {
    throw std::invalid_argument("cmd_vel/spin/tf timeout 必须是有限且 >= 0 的数");
  }
  if (!std::isfinite(publish_rate_hz) || publish_rate_hz <= 0.0) {
    throw std::invalid_argument("publish_rate_hz 必须是有限且 > 0 的数");
  }

  last_cmd_vel_time_ = rclcpp::Time(0, 0, get_clock()->get_clock_type());
  last_cmd_spin_time_ = rclcpp::Time(0, 0, get_clock()->get_clock_type());

  tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
  tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

  cmd_vel_pub_ = create_publisher<geometry_msgs::msg::Twist>("cmd_vel", 10);
  status_pub_ = create_publisher<sentry_interfaces::msg::TfContractStatus>(
    "sentry_frame_adapter/status", 10);
  health_state_pub_ = create_publisher<sentry_interfaces::msg::HealthState>(
    std::string(status_pub_->get_topic_name()) + "/state", 10);

  cmd_vel_sub_ = create_subscription<geometry_msgs::msg::Twist>(
    "cmd_vel_nav2_result", 10,
    [this](const geometry_msgs::msg::Twist::SharedPtr msg) { cmdVelCallback(msg); });
  cmd_spin_sub_ = create_subscription<std_msgs::msg::Float64>(
    "cmd_spin", 10, [this](const std_msgs::msg::Float64::SharedPtr msg) { cmdSpinCallback(msg); });

  const auto period = std::chrono::duration<double>(1.0 / publish_rate_hz);
  timer_ = create_wall_timer(
    std::chrono::duration_cast<std::chrono::nanoseconds>(period),
    [this]() { publishCurrentCommand(); });

  RCLCPP_INFO(
    get_logger(),
    "cmd_vel_adapter started: source=%s target=%s cmd_vel_timeout=%.3f spin_timeout=%.3f tf_timeout=%.3f",
    source_frame_.c_str(), target_frame_.c_str(), cmd_vel_timeout_s_, spin_timeout_s_, tf_timeout_s_);
}

void CmdVelAdapterNode::cmdVelCallback(const geometry_msgs::msg::Twist::SharedPtr msg)
{
  latest_cmd_vel_ = *msg;
  last_cmd_vel_time_ = now();
  publishCurrentCommand();
}

void CmdVelAdapterNode::cmdSpinCallback(const std_msgs::msg::Float64::SharedPtr msg)
{
  cmd_spin_rad_s_ = msg->data;
  last_cmd_spin_time_ = now();
  publishCurrentCommand();
}

bool CmdVelAdapterNode::lookupYaw(double & yaw_rad, rclcpp::Time & tf_stamp)
{
  try {
    const auto transform = tf_buffer_->lookupTransform(source_frame_, target_frame_, tf2::TimePointZero);
    tf_stamp = rclcpp::Time(transform.header.stamp, get_clock()->get_clock_type());
    tf2::Quaternion q;
    tf2::fromMsg(transform.transform.rotation, q);
    double roll = 0.0;
    double pitch = 0.0;
    tf2::Matrix3x3(q).getRPY(roll, pitch, yaw_rad);
    return true;
  } catch (const tf2::TransformException & ex) {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 2000, "Waiting TF %s <- %s: %s", source_frame_.c_str(),
      target_frame_.c_str(), ex.what());
    return false;
  }
}

void CmdVelAdapterNode::publishCurrentCommand()
{
  const auto stamp_now = now();
  if (has_clock_sample_ && stamp_now.nanoseconds() < last_clock_time_ns_) {
    RCLCPP_WARN(get_logger(), "检测到 ROS 时钟回拨，清空速度缓存与 TF buffer 并立即归零");
    resetAfterClockRewind();
  }
  last_clock_time_ns_ = stamp_now.nanoseconds();
  has_clock_sample_ = true;

  const bool cmd_vel_fresh = isFresh(last_cmd_vel_time_, stamp_now, cmd_vel_timeout_s_);
  const bool spin_fresh = isFresh(last_cmd_spin_time_, stamp_now, spin_timeout_s_);

  double yaw_rad = 0.0;
  rclcpp::Time tf_stamp(0, 0, get_clock()->get_clock_type());
  const bool tf_available = lookupYaw(yaw_rad, tf_stamp);
  const bool tf_fresh = tf_available && isFresh(tf_stamp, stamp_now, tf_timeout_s_);
  if (tf_available && !tf_fresh) {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 2000, "TF %s <- %s is stale", source_frame_.c_str(),
      target_frame_.c_str());
  }

  CmdVelAdapterInputState state;
  state.has_valid_tf = tf_available;
  state.has_fresh_tf = tf_fresh;
  state.has_fresh_cmd_vel = cmd_vel_fresh;
  state.yaw = yaw_rad;
  state.cmd_spin = spin_fresh ? cmd_spin_rad_s_ : 0.0;

  const auto input = cmd_vel_fresh ? latest_cmd_vel_ : zeroTwist();
  cmd_vel_pub_->publish(makeCmdVelAdapterOutput(input, state));
  publishStatus(tf_available, tf_fresh, cmd_vel_fresh);
}

void CmdVelAdapterNode::resetAfterClockRewind()
{
  latest_cmd_vel_ = zeroTwist();
  cmd_spin_rad_s_ = 0.0;
  last_cmd_vel_time_ = rclcpp::Time(0, 0, get_clock()->get_clock_type());
  last_cmd_spin_time_ = rclcpp::Time(0, 0, get_clock()->get_clock_type());
  tf_buffer_->clear();
}

void CmdVelAdapterNode::publishStatus(bool tf_available, bool tf_fresh, bool cmd_vel_fresh)
{
  sentry_interfaces::msg::TfContractStatus status;
  status.header.stamp = now();
  status.source_frame = source_frame_;
  status.target_frame = target_frame_;
  status.healthy = tf_available && tf_fresh && cmd_vel_fresh;
  status.missing = !tf_available;
  status.duplicate = false;
  status.stale = (tf_available && !tf_fresh) || !cmd_vel_fresh;
  if (!tf_available) {
    status.diagnostic = "tf_unavailable";
  } else if (!tf_fresh) {
    status.diagnostic = "tf_stale";
  } else if (!cmd_vel_fresh) {
    status.diagnostic = "cmd_vel_stale";
  } else {
    status.diagnostic = "fresh";
  }
  status_pub_->publish(status);
  using State = sentry_interfaces::msg::HealthState;
  uint32_t flags = 0;
  if (!tf_available) {flags |= State::TF_MISSING;}
  if (tf_available && !tf_fresh) {flags |= State::TF_STALE;}
  if (!cmd_vel_fresh) {flags |= State::COMMAND_STALE;}
  auto state = sentry_interfaces::makeHealthState(
    status.header, State::COMPONENT_ADAPTER, status.healthy, !status.healthy, flags, status.diagnostic);
  state.source_frame = source_frame_;
  state.target_frame = target_frame_;
  health_state_pub_->publish(state);
}

}  // namespace sentry_frame_adapter
