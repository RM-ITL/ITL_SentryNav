#include "sentry_frame_adapter/safety_gate_node.hpp"

#include <algorithm>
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
  // 新车入口在只读预检完成前保持零速；解除保持不绕过任何原有门禁。
  declare_parameter<bool>("startup_inhibit", false);
  require_terrain_ = declare_parameter<bool>("require_terrain", false);
  terrain_timeout_s_ = declare_parameter<double>("terrain_timeout_s", 0.3);
  terrain_frame_ = declare_parameter<std::string>("terrain_frame", "odom");
  require_terrain_status_ = declare_parameter<bool>("require_terrain_status", false);
  require_terrain_consumers_ = declare_parameter<bool>("require_terrain_consumers", false);
  if (require_terrain_status_) {require_terrain_ = true;}
  // Kept as a declared legacy option for existing launch files. Strict pairing
  // always requires identical measurement stamps; transport delay is not skew.
  declare_parameter<double>("terrain_pair_tolerance_s", 0.0);
  max_planar_speed_mps_ = declare_parameter<double>("max_planar_speed_mps", -1.0);
  max_angular_speed_radps_ = declare_parameter<double>("max_angular_speed_radps", -1.0);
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
  local_consumer_.source.last_stamp = global_consumer_.source.last_stamp = zero;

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
  // A 批：terrain 状态与数据按同一处理帧配对；未配对/地面失效/输出暂停关闭许可。
  terrain_local_status_sub_ = create_subscription<sentry_interfaces::msg::TerrainCloudStatus>(
    "terrain_map_status", 10,
    [this](sentry_interfaces::msg::TerrainCloudStatus::ConstSharedPtr msg) {
      observeTerrainStatus(terrain_local_, *msg, "terrain_analysis");
    });
  terrain_extended_status_sub_ = create_subscription<sentry_interfaces::msg::TerrainCloudStatus>(
    "terrain_map_ext_status", 10,
    [this](sentry_interfaces::msg::TerrainCloudStatus::ConstSharedPtr msg) {
      observeTerrainStatus(terrain_extended_, *msg, "terrain_analysis_ext");
    });
  local_consumer_sub_ = create_subscription<sentry_interfaces::msg::TerrainConsumerStatus>(
    "local_costmap/terrain_consumer_status", 10,
    [this](sentry_interfaces::msg::TerrainConsumerStatus::ConstSharedPtr msg) {
      observeConsumer(local_consumer_, *msg, "local_costmap");
    });
  global_consumer_sub_ = create_subscription<sentry_interfaces::msg::TerrainConsumerStatus>(
    "global_costmap/terrain_consumer_status", 10,
    [this](sentry_interfaces::msg::TerrainConsumerStatus::ConstSharedPtr msg) {
      observeConsumer(global_consumer_, *msg, "global_costmap");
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
      "safety_gate 以 enabled:=false 启动：健康源不参与许可，命令有效性和速度上限仍生效");
  }
}

void SafetyGateNode::observeTerrain(TerrainState & state, const sensor_msgs::msg::PointCloud2 & msg)
{
  const bool valid_stamp = msg.header.stamp.sec >= 0 && msg.header.stamp.nanosec < 1000000000U &&
    (msg.header.stamp.sec != 0 || msg.header.stamp.nanosec != 0U);
  if (!valid_stamp || msg.header.frame_id != terrain_frame_) {
    state.source.reported_healthy = false;
    return;
  }
  const rclcpp::Time stamp(msg.header.stamp, get_clock()->get_clock_type());
  if (!require_terrain_status_) {
    state.source.last_stamp = now();
    state.source.received_any = true;
    state.source.reported_healthy = true;
    state.measurement_stamp = stamp;
    return;
  }
  if (state.source.received_any && stamp <= state.measurement_stamp) {return;}
  state.pending_cloud_received = true;
  state.pending_cloud_header = msg.header;
  state.pending_cloud_arrival = now();
  pairTerrain(state);
}

void SafetyGateNode::observeTerrainStatus(
  TerrainState & state, const sentry_interfaces::msg::TerrainCloudStatus & msg,
  const char * expected_source)
{
  const bool valid_stamp = msg.header.stamp.sec >= 0 && msg.header.stamp.nanosec < 1000000000U &&
    (msg.header.stamp.sec != 0 || msg.header.stamp.nanosec != 0U);
  if (!valid_stamp || msg.source != expected_source || msg.header.frame_id != terrain_frame_) {
    state.status_received = false;
    return;
  }
  if (state.pending_status) {
    const auto & previous = *state.pending_status;
    if (msg.reset_generation < previous.reset_generation ||
      (msg.reset_generation == previous.reset_generation &&
      rclcpp::Time(msg.header.stamp) < rclcpp::Time(previous.header.stamp))) {
      return;
    }
    if (msg.reset_generation == previous.reset_generation && msg.header.stamp == previous.header.stamp &&
      msg.ground_valid && msg.output_valid && !msg.degraded) {return;}
    if (msg.reset_generation != previous.reset_generation) {
      state.source.received_any = false;
      state.status_received = false;
      state.pending_cloud_received = false;
    }
  }
  state.pending_status = std::make_shared<sentry_interfaces::msg::TerrainCloudStatus>(msg);
  state.pending_status_arrival = now();
  if (!msg.ground_valid || !msg.output_valid || msg.degraded || msg.watermark != msg.header.stamp) {
    // A new unavailable frame revokes the prior pair immediately, even when the
    // producer correctly withholds its invalid cloud.
    state.status_ground_valid = false;
    state.source.reported_healthy = false;
  }
  pairTerrain(state);
}

void SafetyGateNode::pairTerrain(TerrainState & state)
{
  if (!state.pending_status || !state.pending_cloud_received ||
    state.pending_cloud_header != state.pending_status->header) {return;}
  const auto & msg = *state.pending_status;
  state.source.received_any = true;
  state.source.last_stamp = state.pending_cloud_arrival;
  state.source.reported_healthy = true;
  state.measurement_stamp = rclcpp::Time(msg.header.stamp, get_clock()->get_clock_type());
  state.status_received = true;
  state.status_ground_valid = msg.ground_valid && !msg.degraded && msg.watermark == msg.header.stamp;
  state.status_output_valid = msg.output_valid;
  state.status_generation = msg.reset_generation;
  state.status_generation_seen = true;
  state.status_stamp = state.measurement_stamp;
  state.status_arrival = state.pending_status_arrival;
  state.status_valid_until_ns = msg.valid_until.sec >= 0 && msg.valid_until.nanosec < 1000000000U ?
    static_cast<int64_t>(msg.valid_until.sec) * 1000000000LL + msg.valid_until.nanosec : 0;
  state.pending_cloud_received = false;
}

bool SafetyGateNode::terrainStatusPermits(
  const TerrainState & state, const rclcpp::Time & stamp_now) const
{
  if (!state.status_received) {
    return false;
  }
  // 状态到达年龄：状态停滞（处理停滞/节点退出）同样不可用。
  const double status_arrival_age = (stamp_now - state.status_arrival).seconds();
  if (!std::isfinite(status_arrival_age) || status_arrival_age < 0.0 ||
    status_arrival_age > terrain_timeout_s_) {
    return false;
  }
  if (!state.status_ground_valid || !state.status_output_valid ||
    stamp_now.nanoseconds() >= state.status_valid_until_ns || stamp_now < state.status_stamp) {
    return false;
  }
  // Arrival order may differ, but a previous frame cannot authorize the next.
  return state.source.received_any && state.status_stamp == state.measurement_stamp;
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

void SafetyGateNode::observeConsumer(
  ConsumerState & state, const sentry_interfaces::msg::TerrainConsumerStatus & msg,
  const std::string & expected)
{
  if (msg.consumer != expected) {return;}
  const auto valid_time = [](const builtin_interfaces::msg::Time & t) {
      return t.sec >= 0 && t.nanosec < 1000000000U && (t.sec || t.nanosec);
    };
  if (!valid_time(msg.header.stamp) || !valid_time(msg.consumed_at) ||
    !valid_time(msg.valid_until)) {
    state.source.reported_healthy = false;
    return;
  }
  if (state.source.received_any &&
    (msg.reset_generation < state.message.reset_generation ||
    (msg.reset_generation == state.message.reset_generation &&
    rclcpp::Time(msg.consumed_at) <= rclcpp::Time(state.message.consumed_at)))) {
    return;
  }
  state.source.received_any = true;
  state.source.reported_healthy = msg.usable && msg.header.frame_id == terrain_frame_;
  state.source.last_stamp = now();
  state.message = msg;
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
  if (require_terrain_) {
    const auto terrain_source = [&stamp_now, this](const char * name, const TerrainState & terrain) {
      const double received_age = (stamp_now - terrain.source.last_stamp).seconds();
      const double measured_age = (stamp_now - terrain.measurement_stamp).seconds();
      // 两种年龄都必须有效，不能让 max() 把未来戳的负年龄隐藏掉。
      const double age_s = received_age < 0.0 ? received_age :
        (measured_age < 0.0 ? measured_age : std::max(received_age, measured_age));
      // A 批：状态门叠加在既有戳/帧检查上；未配对/地面失效/输出暂停部不可用。
      const bool status_ok = !require_terrain_status_ || terrainStatusPermits(terrain, stamp_now);
      return SafetySource{name, true, terrain.source.received_any, age_s,
        terrain.source.reported_healthy && status_ok};
    };
    const auto terrain_decision = evaluateSafetyGate(
      {terrain_source("terrain_map", terrain_local_),
        terrain_source("terrain_map_ext", terrain_extended_)}, terrain_timeout_s_);
    if (!terrain_decision.allow) {
      decision.diagnostic = decision.allow ? terrain_decision.diagnostic :
        decision.diagnostic + ',' + terrain_decision.diagnostic;
      decision.allow = false;
    }
  }
  if (require_terrain_consumers_) {
    const auto check_consumer = [&](const char * name, const ConsumerState & consumer,
        const TerrainState & terrain) {
        const auto & msg = consumer.message;
        const int64_t now_ns = stamp_now.nanoseconds();
        const int64_t measured = static_cast<int64_t>(msg.header.stamp.sec) * 1000000000LL +
          msg.header.stamp.nanosec;
        const int64_t consumed = static_cast<int64_t>(msg.consumed_at.sec) * 1000000000LL +
          msg.consumed_at.nanosec;
        const int64_t expiry = static_cast<int64_t>(msg.valid_until.sec) * 1000000000LL +
          msg.valid_until.nanosec;
        const bool usable = consumer.source.reported_healthy && measured <= consumed &&
          consumed <= now_ns && now_ns < expiry &&
          now_ns - measured <= static_cast<int64_t>(terrain_timeout_s_ * 1e9) &&
          terrain.status_generation_seen && msg.reset_generation == terrain.status_generation;
        return SafetySource{name, true, consumer.source.received_any,
          (stamp_now - consumer.source.last_stamp).seconds(), usable};
      };
    const auto consumers = evaluateSafetyGate(
      {check_consumer("local_costmap", local_consumer_, terrain_local_),
        check_consumer("global_costmap", global_consumer_, terrain_extended_)}, terrain_timeout_s_);
    if (!consumers.allow) {
      decision.diagnostic = decision.allow ? consumers.diagnostic :
        decision.diagnostic + ',' + consumers.diagnostic;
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
  for (SourceState * state : {&sensor_, &localization_, &frame_, &bridge_,
    &local_consumer_.source, &global_consumer_.source}) {
    state->received_any = false;
    state->reported_healthy = false;
    state->last_stamp = zero;
  }
  for (TerrainState * terrain : {&terrain_local_, &terrain_extended_}) {
    terrain->source.received_any = false;
    terrain->source.reported_healthy = false;
    terrain->source.last_stamp = zero;
    terrain->measurement_stamp = zero;
    terrain->pending_cloud_received = false;
    terrain->pending_status.reset();
    terrain->status_received = false;
    terrain->status_ground_valid = false;
    terrain->status_output_valid = false;
    terrain->status_generation_seen = false;
    terrain->status_generation = 0;
    terrain->status_stamp = zero;
    terrain->status_arrival = zero;
  }
  latest_cmd_vel_ = zeroTwist();
  last_cmd_vel_time_ = zero;
  recovery_.healthy_for_s = 0.0;
}

}  // namespace sentry_frame_adapter
