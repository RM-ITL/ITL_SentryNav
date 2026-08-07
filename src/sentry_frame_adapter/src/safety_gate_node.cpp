#include "sentry_frame_adapter/safety_gate_node.hpp"

#include <chrono>
#include <cmath>
#include <stdexcept>
#include <vector>

#include "sentry_frame_adapter/twist_transform.hpp"

namespace sentry_frame_adapter
{

SafetyGateNode::SafetyGateNode(const rclcpp::NodeOptions & options)
: Node("safety_gate", options)
{
  health_timeout_s_ = declare_parameter<double>("health_timeout_s", 1.0);
  cmd_vel_timeout_s_ = declare_parameter<double>("cmd_vel_timeout_s", 0.5);
  recovery_hold_s_ = declare_parameter<double>("recovery_hold_s", 0.5);
  enabled_ = declare_parameter<bool>("enabled", true);
  const double publish_rate_hz = declare_parameter<double>("publish_rate_hz", 50.0);

  sensor_.required = declare_parameter<bool>("require_sensor_health", true);
  localization_.required = declare_parameter<bool>("require_localization_status", true);
  frame_.required = declare_parameter<bool>("require_frame_status", true);
  // 默认不要求 bridge：仿真链里没有 sentry_bridge，若默认必需则仿真永久拒绝。
  // 实车入口显式传 true。
  bridge_.required = declare_parameter<bool>("require_bridge_status", false);

  if (
    !std::isfinite(health_timeout_s_) || health_timeout_s_ < 0.0 ||
    !std::isfinite(cmd_vel_timeout_s_) || cmd_vel_timeout_s_ < 0.0 ||
    !std::isfinite(recovery_hold_s_) || recovery_hold_s_ < 0.0)
  {
    throw std::invalid_argument("health/cmd_vel timeout 与 recovery_hold 必须有限且 >= 0");
  }
  if (!std::isfinite(publish_rate_hz) || publish_rate_hz <= 0.0) {
    throw std::invalid_argument("publish_rate_hz 必须是有限且 > 0 的数");
  }

  const auto zero = rclcpp::Time(0, 0, get_clock()->get_clock_type());
  sensor_.last_stamp = zero;
  localization_.last_stamp = zero;
  frame_.last_stamp = zero;
  bridge_.last_stamp = zero;
  last_cmd_vel_time_ = zero;

  cmd_vel_sub_ = create_subscription<geometry_msgs::msg::Twist>(
    "cmd_vel_in", 10,
    std::bind(&SafetyGateNode::onCmdVel, this, std::placeholders::_1));

  // 四路健康源。这是它们在本仓的第一个订阅者。
  sensor_sub_ = create_subscription<sentry_interfaces::msg::SensorHealth>(
    "sensor_health", 10,
    [this](sentry_interfaces::msg::SensorHealth::ConstSharedPtr msg) {
      observe("sensor", msg->healthy);
    });
  localization_sub_ = create_subscription<sentry_interfaces::msg::SensorHealth>(
    "localization_status", 10,
    [this](sentry_interfaces::msg::SensorHealth::ConstSharedPtr msg) {
      observe("localization", msg->healthy);
    });
  frame_sub_ = create_subscription<sentry_interfaces::msg::TfContractStatus>(
    "frame_status", 10,
    [this](sentry_interfaces::msg::TfContractStatus::ConstSharedPtr msg) {
      // cmd_vel_stale 不算故障：未导航时 Nav2 本就不发速度，adapter 如实报 stale。
      // 若把它算故障，门会在"一切正常但还没下发目标"时拒绝，而恢复保持时间又会让
      // 第一段速度被吞掉。真正要拦的是 TF 缺失/过期。
      const bool tf_ok = !msg->missing && msg->diagnostic != "tf_stale";
      observe("frame", tf_ok);
    });
  bridge_sub_ = create_subscription<sentry_interfaces::msg::BridgeStatus>(
    "bridge_status", 10,
    [this](sentry_interfaces::msg::BridgeStatus::ConstSharedPtr msg) {
      observe("bridge", msg->online && !msg->degraded);
    });

  cmd_vel_pub_ = create_publisher<geometry_msgs::msg::Twist>("cmd_vel_out", 10);
  status_pub_ = create_publisher<sentry_interfaces::msg::SensorHealth>("safety_gate/status", 10);

  const auto period = std::chrono::duration<double>(1.0 / publish_rate_hz);
  timer_ = create_wall_timer(
    std::chrono::duration_cast<std::chrono::nanoseconds>(period),
    std::bind(&SafetyGateNode::onTick, this));

  if (!enabled_) {
    RCLCPP_WARN(
      get_logger(),
      "safety_gate 以 enabled:=false 启动：速度将无条件透传，四路健康不参与许可");
  }
}

void SafetyGateNode::observe(const std::string & name, bool healthy)
{
  SourceState * state = nullptr;
  if (name == "sensor") {
    state = &sensor_;
  } else if (name == "localization") {
    state = &localization_;
  } else if (name == "frame") {
    state = &frame_;
  } else if (name == "bridge") {
    state = &bridge_;
  }
  if (state == nullptr) {
    return;
  }
  // 用**到达时刻**而不是消息 header 戳：这里判的是"发布者还活着吗"，而 header 戳可能
  // 继承自更早的传感器数据（红线 7 要求派生数据继承输入戳），拿它算新鲜度会把正常的
  // 传感器延迟误判成发布者掉线。
  state->last_stamp = now();
  state->received_any = true;
  state->reported_healthy = healthy;
}

void SafetyGateNode::onCmdVel(geometry_msgs::msg::Twist::ConstSharedPtr msg)
{
  latest_cmd_vel_ = *msg;
  last_cmd_vel_time_ = now();
}

void SafetyGateNode::onTick()
{
  const auto stamp_now = now();
  if (has_clock_sample_ && stamp_now.nanoseconds() < last_clock_time_ns_) {
    RCLCPP_WARN(get_logger(), "检测到 ROS 时钟回拨，safety_gate 清状态并立即关闭");
    resetAfterClockRewind();
  }
  const double dt_s = has_clock_sample_ ?
    static_cast<double>(stamp_now.nanoseconds() - last_clock_time_ns_) * 1e-9 : 0.0;
  last_clock_time_ns_ = stamp_now.nanoseconds();
  has_clock_sample_ = true;

  const auto age = [&stamp_now](const SourceState & state) {
    return (stamp_now - state.last_stamp).seconds();
  };
  const std::vector<SafetySource> sources{
    {"sensor", sensor_.required, sensor_.received_any, age(sensor_), sensor_.reported_healthy},
    {"localization", localization_.required, localization_.received_any, age(localization_),
      localization_.reported_healthy},
    {"frame", frame_.required, frame_.received_any, age(frame_), frame_.reported_healthy},
    {"bridge", bridge_.required, bridge_.received_any, age(bridge_), bridge_.reported_healthy},
  };

  auto decision = evaluateSafetyGate(sources, health_timeout_s_);
  const bool held = stepRecoveryHold(recovery_, decision.allow, dt_s, recovery_hold_s_);
  const bool healthy_now = decision.allow;
  bool allow = held;

  if (!enabled_) {
    // 显式旁通。仍然照常发布状态，这样"门被关掉了"本身是可观测的。
    allow = true;
  }

  geometry_msgs::msg::Twist out = zeroTwist();
  if (allow) {
    // 上游速度自身也要新鲜：门放行不代表可以复读一条过期命令。
    if (isFreshAge((stamp_now - last_cmd_vel_time_).seconds(), cmd_vel_timeout_s_) &&
      last_cmd_vel_time_.nanoseconds() > 0)
    {
      out = latest_cmd_vel_;
    }
  }
  cmd_vel_pub_->publish(out);

  sentry_interfaces::msg::SensorHealth status;
  status.header.stamp = stamp_now;
  status.sensor_name = "safety_gate";
  status.healthy = allow;
  status.degraded = !allow;
  if (!enabled_) {
    status.diagnostic = "disabled_bypass:" + decision.diagnostic;
  } else if (healthy_now && !held) {
    status.diagnostic = "recovery_hold";
  } else {
    status.diagnostic = decision.diagnostic;
  }
  status_pub_->publish(status);

  if (allow != last_allow_ || !logged_once_) {
    RCLCPP_INFO(
      get_logger(), "safety_gate %s: %s", allow ? "放行" : "拒绝", status.diagnostic.c_str());
    last_allow_ = allow;
    logged_once_ = true;
  }
}

void SafetyGateNode::resetAfterClockRewind()
{
  const auto zero = rclcpp::Time(0, 0, get_clock()->get_clock_type());
  for (SourceState * state : {&sensor_, &localization_, &frame_, &bridge_}) {
    state->received_any = false;
    state->reported_healthy = false;
    state->last_stamp = zero;
  }
  latest_cmd_vel_ = zeroTwist();
  last_cmd_vel_time_ = zero;
  recovery_.healthy_for_s = 0.0;
}

}  // namespace sentry_frame_adapter
