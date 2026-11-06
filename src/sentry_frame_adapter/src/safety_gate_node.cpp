#include "sentry_frame_adapter/safety_gate_node.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <stdexcept>
#include <vector>

#include "sentry_frame_adapter/twist_transform.hpp"

namespace sentry_frame_adapter
{
namespace
{

void addSourceState(
  sentry_interfaces::msg::HealthState & state, const SafetySource & source, double timeout)
{
  using State = sentry_interfaces::msg::HealthState;
  if (!source.required) {return;}
  uint8_t mask = 0;
  if (source.name == "sensor") {mask = State::SOURCE_SENSOR;}
  else if (source.name == "localization") {mask = State::SOURCE_LOCALIZATION;}
  else if (source.name == "frame") {mask = State::SOURCE_ADAPTER;}
  else if (source.name == "bridge") {mask = State::SOURCE_BRIDGE;}
  else if (source.name == "terrain_map") {mask = State::SOURCE_TERRAIN;}
  else if (source.name == "terrain_map_ext") {mask = State::SOURCE_TERRAIN_EXT;}
  else {state.flags |= State::UNKNOWN_FAULT;}
  state.required_sources |= mask;
  switch (classifySafetySource(source, timeout)) {
    case SafetySourceVerdict::NoData:
      state.missing_sources |= mask;
      state.flags |= State::SOURCE_MISSING;
      break;
    case SafetySourceVerdict::Stale:
      state.stale_sources |= mask;
      state.flags |= State::SOURCE_STALE;
      break;
    case SafetySourceVerdict::Unhealthy:
      state.unhealthy_sources |= mask;
      state.flags |= State::SOURCE_UNHEALTHY;
      break;
    default:
      break;
  }
}

}  // namespace

SafetyGateNode::SafetyGateNode(const rclcpp::NodeOptions & options)
: Node("safety_gate", options)
{
  rcl_interfaces::msg::ParameterDescriptor startup_descriptor;
  startup_descriptor.read_only = true;
  startup_descriptor.description = "Read once at construction; restart the node to change it.";
  health_timeout_s_ = declare_parameter<double>("health_timeout_s", 1.0, startup_descriptor);
  cmd_vel_timeout_s_ = declare_parameter<double>("cmd_vel_timeout_s", 0.5, startup_descriptor);
  recovery_hold_s_ = declare_parameter<double>("recovery_hold_s", 0.5, startup_descriptor);
  enabled_ = declare_parameter<bool>("enabled", true, startup_descriptor);
  // 新车入口在只读预检完成前保持零速；解除保持不绕过任何原有门禁。
  declare_parameter<bool>("startup_inhibit", false);
  require_terrain_ = declare_parameter<bool>("require_terrain", false, startup_descriptor);
  terrain_timeout_s_ = declare_parameter<double>("terrain_timeout_s", 0.3, startup_descriptor);
  terrain_frame_ = declare_parameter<std::string>("terrain_frame", "odom", startup_descriptor);
  max_planar_speed_mps_ = declare_parameter<double>("max_planar_speed_mps", -1.0, startup_descriptor);
  max_angular_speed_radps_ = declare_parameter<double>("max_angular_speed_radps", -1.0, startup_descriptor);
  const double publish_rate_hz = declare_parameter<double>("publish_rate_hz", 50.0, startup_descriptor);

  sensor_.required = declare_parameter<bool>("require_sensor_health", true, startup_descriptor);
  localization_.required = declare_parameter<bool>("require_localization_status", true, startup_descriptor);
  frame_.required = declare_parameter<bool>("require_frame_status", true, startup_descriptor);
  // 默认不要求 bridge：仿真链里没有 sentry_bridge，若默认必需则仿真永久拒绝。
  // 实车入口显式传 true。
  bridge_.required = declare_parameter<bool>("require_bridge_status", false, startup_descriptor);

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
  if (!std::isfinite(terrain_timeout_s_) || terrain_timeout_s_ <= 0.0 || terrain_frame_.empty()) {
    throw std::invalid_argument("terrain_timeout_s 必须是有限正数，terrain_frame 不能为空");
  }
  for (const double limit : {max_planar_speed_mps_, max_angular_speed_radps_}) {
    if (!std::isfinite(limit) || (limit < 0.0 && limit != -1.0)) {
      throw std::invalid_argument("速度上限必须有限且 >= 0；仅 -1 表示不附加上限");
    }
  }

  const auto zero = rclcpp::Time(0, 0, get_clock()->get_clock_type());
  sensor_.last_stamp = zero;
  localization_.last_stamp = zero;
  frame_.last_stamp = zero;
  bridge_.last_stamp = zero;
  for (TerrainState * terrain : {&terrain_local_, &terrain_extended_}) {
    terrain->source.last_stamp = zero;
    terrain->measurement_stamp = zero;
  }
  last_cmd_vel_time_ = zero;

  cmd_vel_sub_ = create_subscription<geometry_msgs::msg::Twist>(
    "cmd_vel_in", 10,
    std::bind(&SafetyGateNode::onCmdVel, this, std::placeholders::_1));

  // 四路健康源。这是它们在本仓的第一个订阅者。
  sensor_sub_ = create_subscription<sentry_interfaces::msg::SensorHealth>(
    "sensor_health", 10,
    [this](sentry_interfaces::msg::SensorHealth::ConstSharedPtr msg) {
      observe("sensor", msg->healthy && !msg->degraded);
    });
  localization_sub_ = create_subscription<sentry_interfaces::msg::SensorHealth>(
    "localization_status", 10,
    [this](sentry_interfaces::msg::SensorHealth::ConstSharedPtr msg) {
      observe("localization", msg->healthy && !msg->degraded);
    });
  frame_sub_ = create_subscription<sentry_interfaces::msg::TfContractStatus>(
    "frame_status", 10,
    [this](sentry_interfaces::msg::TfContractStatus::ConstSharedPtr msg) {
      // adapter 的输出没有命令时本来就必须是零速，因此 cmd_vel_stale 也按结构化
      // stale 位拒绝健康许可；收到新命令后会重新进入恢复保持。不能只靠 diagnostic
      // 文本绕过 missing/duplicate/stale/healthy 这些结构化故障位。
      const bool tf_ok = msg->healthy && !msg->missing && !msg->duplicate && !msg->stale;
      observe("frame", tf_ok);
    });
  bridge_sub_ = create_subscription<sentry_interfaces::msg::BridgeStatus>(
    "bridge_status", 10,
    [this](sentry_interfaces::msg::BridgeStatus::ConstSharedPtr msg) {
      // MODE_MOCK 只代表节点可运行，不代表物理串口存在；真实执行门不得放行它。
      const bool serial_link_healthy =
        msg->mode == sentry_interfaces::msg::BridgeStatus::MODE_SERIAL &&
        msg->online && !msg->degraded;
      observe("bridge", serial_link_healthy);
    });

  // 原始传感器与定位仍正常，不代表 loam/terrain 处理链还在工作。
  // 导航入口要求这两路真实派生数据；仅靠健康心跳会在地形节点退出后继续行驶。
  terrain_local_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
    "terrain_map", rclcpp::SensorDataQoS(),
    [this](sensor_msgs::msg::PointCloud2::ConstSharedPtr msg) {
      observeTerrain(terrain_local_, *msg);
    });
  terrain_extended_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
    "terrain_map_ext", rclcpp::SensorDataQoS(),
    [this](sensor_msgs::msg::PointCloud2::ConstSharedPtr msg) {
      observeTerrain(terrain_extended_, *msg);
    });

  cmd_vel_pub_ = create_publisher<geometry_msgs::msg::Twist>("cmd_vel_out", 10);
  status_pub_ = create_publisher<sentry_interfaces::msg::SensorHealth>("safety_gate/status", 10);
  health_state_pub_ = create_publisher<sentry_interfaces::msg::HealthState>(
    std::string(status_pub_->get_topic_name()) + "/state", 10);

  const auto period = std::chrono::duration<double>(1.0 / publish_rate_hz);
  timer_ = create_wall_timer(
    std::chrono::duration_cast<std::chrono::nanoseconds>(period),
    std::bind(&SafetyGateNode::onTick, this));

  if (!enabled_) {
    RCLCPP_WARN(
      get_logger(),
      "safety_gate 以 enabled:=false 启动：健康源不参与许可，命令有效性和速度上限仍生效");
  }
}

void SafetyGateNode::observeTerrain(TerrainState & state, const sensor_msgs::msg::PointCloud2 & msg)
{
  state.source.last_stamp = now();
  state.source.received_any = true;
  const bool valid_stamp = msg.header.stamp.sec >= 0 && msg.header.stamp.nanosec < 1000000000U &&
    (msg.header.stamp.sec != 0 || msg.header.stamp.nanosec != 0U);
  state.source.reported_healthy = valid_stamp && msg.header.frame_id == terrain_frame_;
  state.measurement_stamp = valid_stamp ?
    rclcpp::Time(msg.header.stamp, get_clock()->get_clock_type()) :
    rclcpp::Time(0, 0, get_clock()->get_clock_type());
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
  std::vector<SafetySource> terrain_sources;
  if (require_terrain_) {
    const auto terrain_source = [&stamp_now](const char * name, const TerrainState & terrain) {
      const double received_age = (stamp_now - terrain.source.last_stamp).seconds();
      const double measured_age = (stamp_now - terrain.measurement_stamp).seconds();
      // 两种年龄都必须有效，不能让 max() 把未来戳的负年龄隐藏掉。
      const double age_s = received_age < 0.0 ? received_age :
        (measured_age < 0.0 ? measured_age : std::max(received_age, measured_age));
      return SafetySource{name, true, terrain.source.received_any, age_s,
        terrain.source.reported_healthy};
    };
    terrain_sources = {terrain_source("terrain_map", terrain_local_),
      terrain_source("terrain_map_ext", terrain_extended_)};
    const auto terrain_decision = evaluateSafetyGate(terrain_sources, terrain_timeout_s_);
    if (!terrain_decision.allow) {
      decision.diagnostic = decision.allow ? terrain_decision.diagnostic :
        decision.diagnostic + ',' + terrain_decision.diagnostic;
      decision.allow = false;
    }
  }
  const bool cmd_vel_received = last_cmd_vel_time_.nanoseconds() > 0;
  const bool cmd_vel_fresh = cmd_vel_received &&
    isFreshAge((stamp_now - last_cmd_vel_time_).seconds(), cmd_vel_timeout_s_);
  const bool cmd_vel_finite = isFiniteTwist(latest_cmd_vel_);
  const bool command_safe = cmd_vel_fresh && cmd_vel_finite;
  const bool held = stepRecoveryHold(recovery_, decision.allow && command_safe, dt_s, recovery_hold_s_);
  const bool healthy_now = decision.allow && command_safe;
  bool allow = held;

  if (!enabled_) {
    // 显式旁通仍不能把 NaN/Inf 送给下游。旁通只跳过健康源许可，不跳过数据合法性。
    allow = true;
  }
  const bool startup_inhibit = get_parameter("startup_inhibit").as_bool();
  allow = allow && !startup_inhibit;

  geometry_msgs::msg::Twist out = zeroTwist();
  bool limited = false;
  if (allow && command_safe) {
    out = latest_cmd_vel_;
    // 按平面模长限幅，保持经 adapter 旋转后的方向，避免逐轴限幅使方向改变。
    // 限制位于所有 Nav2 行为和 /cmd_spin 汇合之后，健康旁通也不绕过速度上限。
    const double speed = std::hypot(out.linear.x, out.linear.y);
    if (max_planar_speed_mps_ >= 0.0 && speed > max_planar_speed_mps_) {
      const double scale = max_planar_speed_mps_ / speed;
      out.linear.x *= scale;
      out.linear.y *= scale;
      limited = true;
    }
    if (max_angular_speed_radps_ >= 0.0 && std::abs(out.angular.z) > max_angular_speed_radps_) {
      out.angular.z = std::copysign(max_angular_speed_radps_, out.angular.z);
      limited = true;
    }
  }
  cmd_vel_pub_->publish(out);

  sentry_interfaces::msg::SensorHealth status;
  status.header.stamp = stamp_now;
  status.sensor_name = "safety_gate";
  status.healthy = allow && command_safe;
  status.degraded = !status.healthy;
  if (!cmd_vel_finite) {
    status.diagnostic = "cmd_vel_nonfinite";
  } else if (!enabled_) {
    status.diagnostic = "disabled_bypass:" + decision.diagnostic;
  } else if (!cmd_vel_fresh) {
    status.diagnostic = "cmd_vel_stale";
  } else if (healthy_now && !held) {
    status.diagnostic = "recovery_hold";
  } else {
    status.diagnostic = limited ? "speed_limited:" + decision.diagnostic : decision.diagnostic;
  }
  if (startup_inhibit) {
    status.diagnostic = "startup_inhibit:" + status.diagnostic;
  }
  status_pub_->publish(status);
  using State = sentry_interfaces::msg::HealthState;
  auto structured = sentry_interfaces::makeHealthState(
    status.header, State::COMPONENT_GATE, status.healthy, status.degraded, 0, status.diagnostic);
  for (const auto & source : sources) {addSourceState(structured, source, health_timeout_s_);}
  for (const auto & source : terrain_sources) {addSourceState(structured, source, terrain_timeout_s_);}
  if (std::none_of(sources.begin(), sources.end(), [](const auto & source) {return source.required;})) {
    structured.flags |= State::NO_REQUIRED_SOURCES;
  }
  if (!cmd_vel_finite) {structured.flags |= State::COMMAND_INVALID;}
  if (!cmd_vel_fresh) {structured.flags |= State::COMMAND_STALE;}
  if (!enabled_) {structured.flags |= State::BYPASS;}
  if (healthy_now && !held) {structured.flags |= State::RECOVERY_HOLD;}
  if (startup_inhibit) {structured.flags |= State::STARTUP_INHIBIT;}
  if (limited) {structured.flags |= State::SPEED_LIMITED;}
  health_state_pub_->publish(structured);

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
  for (TerrainState * terrain : {&terrain_local_, &terrain_extended_}) {
    terrain->source.received_any = false;
    terrain->source.reported_healthy = false;
    terrain->source.last_stamp = zero;
    terrain->measurement_stamp = zero;
  }
  latest_cmd_vel_ = zeroTwist();
  last_cmd_vel_time_ = zero;
  recovery_.healthy_for_s = 0.0;
}

}  // namespace sentry_frame_adapter
