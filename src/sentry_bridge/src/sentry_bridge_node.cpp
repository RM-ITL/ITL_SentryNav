// sentry_bridge：比赛主链唯一串口 owner（红线 1）。
//
// 协议真源：本包 PROTOCOL.md（wire v3）。本节点是**字节级多路复用器，不是语义合并器**
// （协议 §2）：每个下行帧由唯一一个业务进程填满整帧，bridge 不跨进程拼字段。
//
// 两种模式：
//  - mock（默认）：不开串口，发零值上行话题，保持无硬件环境下链路可启动
//  - serial：真实收发。use_serial:=true mock_serial:=false
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include <autoaim_msgs/msg/gimbal_cmd.hpp>
#include <autoaim_msgs/msg/gimbal_state.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <sentry_interfaces/msg/bridge_status.hpp>
#include <sentry_interfaces/health_state.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_srvs/srv/trigger.hpp>

#include "sentry_bridge/bridge_core.hpp"
#include "sentry_bridge/codec.hpp"
#include "sentry_bridge/frame_parser.hpp"
#include "sentry_bridge/protocol.hpp"
#include "sentry_bridge/serial_port.hpp"

namespace sentry_bridge
{

using protocol::Header;

namespace
{

bool finiteChassisCommand(const geometry_msgs::msg::Twist & twist)
{
  return protocol::finiteFloat32(twist.linear.x) && protocol::finiteFloat32(twist.linear.y) &&
         protocol::finiteFloat32(twist.angular.z);
}

bool finiteGimbalAngles(const autoaim_msgs::msg::GimbalCmd & command)
{
  return protocol::finiteFloat32(static_cast<double>(command.yaw)) &&
         protocol::finiteFloat32(static_cast<double>(command.pitch));
}

bool finiteGimbalCommand(const autoaim_msgs::msg::GimbalCmd & command)
{
  return finiteGimbalAngles(command) && std::isfinite(command.yaw_vel) &&
         std::isfinite(command.pitch_vel) && std::isfinite(command.yaw_acc) &&
         std::isfinite(command.pitch_acc);
}

std::string hexByte(uint8_t value)
{
  constexpr char kHex[] = "0123456789ABCDEF";
  std::string result = "0x";
  result += kHex[(value >> 4U) & 0x0FU];
  result += kHex[value & 0x0FU];
  return result;
}

}  // namespace

class SentryBridgeNode final : public rclcpp::Node
{
public:
  explicit SentryBridgeNode(const rclcpp::NodeOptions & options)
  : Node("sentry_bridge", options)
  {
    use_serial_ = declare_parameter<bool>("use_serial", false);
    mock_serial_ = declare_parameter<bool>("mock_serial", true);
    device_name_ = declare_parameter<std::string>("device_name", "/dev/gimbal");
    baudrate_ = declare_parameter<int>("baudrate", 115200);
    status_rate_hz_ = declare_parameter<double>("status_rate_hz", 20.0);
    gimbal_rate_hz_ = declare_parameter<double>("gimbal_rate_hz", 100.0);

    // 下行频率，与协议 §5.1 一致
    chassis_tx_rate_hz_ = declare_parameter<double>("chassis_tx_rate_hz", 50.0);
    gimbal_tx_rate_hz_ = declare_parameter<double>("gimbal_tx_rate_hz", 100.0);
    decision_tx_rate_hz_ = declare_parameter<double>("decision_tx_rate_hz", 20.0);

    cmd_vel_timeout_s_ = declare_parameter<double>("cmd_vel_timeout_s", 0.2);
    gimbal_cmd_timeout_s_ = declare_parameter<double>("gimbal_cmd_timeout_s", 0.2);
    decision_timeout_s_ = declare_parameter<double>("decision_timeout_s", 0.5);
    uplink_timeout_s_ = declare_parameter<double>("uplink_timeout_s", 0.5);
    shoot_state_timeout_s_ = declare_parameter<double>("shoot_state_timeout_s", 0.5);

    // fail-closed 传统：没有决策发布者时许可位取 false（协议 §7.1.1）
    decision_default_permit_ = declare_parameter<bool>("decision_default_permit", false);
    // 反变换结果发布开关。默认开，但只进诊断话题（协议 §6.6.1 ③）
    publish_gimbal_frame_feedback_ =
      declare_parameter<bool>("publish_gimbal_frame_feedback", true);

    if (device_name_.empty()) {
      throw std::invalid_argument("device_name 不能为空");
    }
    if (baudrate_ <= 0) {
      throw std::invalid_argument("baudrate 必须是正数");
    }
    const bool supported_baudrate =
      baudrate_ == 9600 || baudrate_ == 19200 || baudrate_ == 38400 ||
      baudrate_ == 57600 || baudrate_ == 115200 || baudrate_ == 230400 ||
      baudrate_ == 460800 || baudrate_ == 921600;
    if (!supported_baudrate) {
      throw std::invalid_argument("baudrate 不是当前 SerialPort 支持的速率");
    }
    const auto require_positive_rate = [](double value, const char * name) {
      if (!std::isfinite(value) || value <= 0.0) {
        throw std::invalid_argument(std::string(name) + " 必须是有限且 > 0 的数");
      }
    };
    require_positive_rate(status_rate_hz_, "status_rate_hz");
    require_positive_rate(gimbal_rate_hz_, "gimbal_rate_hz");
    require_positive_rate(chassis_tx_rate_hz_, "chassis_tx_rate_hz");
    require_positive_rate(gimbal_tx_rate_hz_, "gimbal_tx_rate_hz");
    require_positive_rate(decision_tx_rate_hz_, "decision_tx_rate_hz");
    const auto require_timeout = [](double value, const char * name) {
      if (!std::isfinite(value) || value < 0.0) {
        throw std::invalid_argument(std::string(name) + " 必须是有限且 >= 0 的数");
      }
    };
    require_timeout(cmd_vel_timeout_s_, "cmd_vel_timeout_s");
    require_timeout(gimbal_cmd_timeout_s_, "gimbal_cmd_timeout_s");
    require_timeout(decision_timeout_s_, "decision_timeout_s");
    require_timeout(uplink_timeout_s_, "uplink_timeout_s");
    require_timeout(shoot_state_timeout_s_, "shoot_state_timeout_s");

    // --- 下行输入（三个 owner，互不相干）---
    cmd_vel_sub_ = create_subscription<geometry_msgs::msg::Twist>(
      "cmd_vel", 10,
      [this](geometry_msgs::msg::Twist::SharedPtr msg) {
        last_cmd_vel_ = *msg;
        last_cmd_vel_time_ = now();
      });
    gimbal_cmd_sub_ = create_subscription<autoaim_msgs::msg::GimbalCmd>(
      "gimbal/cmd", 10,
      [this](autoaim_msgs::msg::GimbalCmd::SharedPtr msg) {
        last_gimbal_cmd_ = *msg;
        last_gimbal_cmd_time_ = now();
      });
    gimbal_permit_sub_ = create_subscription<std_msgs::msg::Bool>(
      "decision/gimbal_permit", 10,
      [this](std_msgs::msg::Bool::SharedPtr msg) {
        gimbal_permit_ = msg->data;
        last_gimbal_permit_time_ = now();
      });
    fire_permit_sub_ = create_subscription<std_msgs::msg::Bool>(
      "decision/fire_permit", 10,
      [this](std_msgs::msg::Bool::SharedPtr msg) {
        fire_permit_ = msg->data;
        last_fire_permit_time_ = now();
      });

    // --- 上行输出 ---
    bridge_status_pub_ = create_publisher<sentry_interfaces::msg::BridgeStatus>(
      "sentry_bridge/status", 10);
    health_state_pub_ = create_publisher<sentry_interfaces::msg::HealthState>(
      std::string(bridge_status_pub_->get_topic_name()) + "/state", 10);
    joint_state_pub_ = create_publisher<sensor_msgs::msg::JointState>(
      "serial/gimbal_joint_state", 10);
    gimbal_state_pub_ = create_publisher<autoaim_msgs::msg::GimbalState>("gimbal/state", 10);
    reset_link_status_service_ = create_service<std_srvs::srv::Trigger>(
      "~/reset_link_status",
      [this](
        const std::shared_ptr<rmw_request_id_t> /*request_header*/,
        const std::shared_ptr<std_srvs::srv::Trigger::Request> /*request*/,
        std::shared_ptr<std_srvs::srv::Trigger::Response> response) {
        if (!realSerialRequested() || !port_.isOpen() || proto_version_mismatch_ != 0 ||
          !isFresh(ageSeconds(last_link_status_time_), uplink_timeout_s_) ||
          current_timeout_flags_ != 0U)
        {
          response->success = false;
          response->message = "reset refused: require fresh compatible B3 with current_timeout_flags=0x00";
          return;
        }
        const auto previous = timeout_flags_;
        const auto previous_invalid = invalid_timeout_flags_;
        timeout_flags_ = 0;
        invalid_timeout_flags_ = 0;
        response->success = true;
        response->message = "cleared host timeout_flags=" + hexByte(previous) +
          " invalid_timeout_flags=" + hexByte(previous_invalid) +
          "; history_timeout_flags=" + hexByte(history_timeout_flags_) + " retained";
        RCLCPP_WARN(
          get_logger(), "Host LinkStatus recovery acknowledged (previous=%s invalid=%s history=%s)",
          hexByte(previous).c_str(), hexByte(previous_invalid).c_str(),
          hexByte(history_timeout_flags_).c_str());
      });
    // 底盘系原始反馈：给决策与诊断（协议 §6.6.1）
    chassis_state_pub_ = create_publisher<geometry_msgs::msg::Twist>("chassis/state", 10);
    // 云台系反变换结果：**独立话题，不复用任何现役话题名**（协议 §6.6.1 ③）
    chassis_feedback_gimbal_pub_ =
      create_publisher<geometry_msgs::msg::Twist>("chassis/feedback_gimbal_frame", 10);

    const auto to_period = [](double hz) {
      return std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::duration<double>(1.0 / hz));
    };

    status_timer_ = create_wall_timer(
      to_period(status_rate_hz_), [this]() { publishStatus(); });

    if (realSerialRequested()) {
      startSerialMode(to_period);
    } else {
      gimbal_timer_ = create_wall_timer(
        to_period(gimbal_rate_hz_), [this]() { publishMockGimbal(); });
      RCLCPP_INFO(get_logger(), "Mock serial bridge active; no serial port will be opened");
    }
  }

private:
  bool realSerialRequested() const { return use_serial_ && !mock_serial_; }

  template<typename PeriodFn>
  void startSerialMode(const PeriodFn & to_period)
  {
    std::string error;
    if (!port_.open(device_name_, baudrate_, error)) {
      // 打不开就周期报错并保持 degraded。不 throw：safety_gate 是 fail-closed
      // （gate_require_bridge 默认 true），degraded 已经足够阻止车动，而进程活着
      // 才能在设备恢复后自愈。
      RCLCPP_ERROR(get_logger(), "Failed to open %s: %s", device_name_.c_str(), error.c_str());
      scheduleReopen();
    } else {
      resetLinkSession("initial open");
      RCLCPP_INFO(
        get_logger(), "Serial opened: %s (proto v%u)", device_name_.c_str(),
        static_cast<unsigned>(protocol::kProtoVersion));
    }

    // 读循环跑得比最高上行频率（0xB1 ≥200 Hz）快，避免内核缓冲堆积
    read_timer_ = create_wall_timer(std::chrono::milliseconds(2), [this]() { pumpRead(); });

    // 三条下行独立定时器：一路停发不影响另外两路（协议 §2 拆帧的直接收益）
    chassis_tx_timer_ = create_wall_timer(
      to_period(chassis_tx_rate_hz_), [this]() { sendChassisCmd(); });
    gimbal_tx_timer_ = create_wall_timer(
      to_period(gimbal_tx_rate_hz_), [this]() { sendGimbalCmd(); });
    decision_tx_timer_ = create_wall_timer(
      to_period(decision_tx_rate_hz_), [this]() { sendDecisionCmd(); });
  }

  void scheduleReopen()
  {
    if (!reopen_timer_) {
      reopen_timer_ = create_wall_timer(std::chrono::seconds(2), [this]() { tryReopen(); });
    }
  }

  /// 清除当前会话的业务状态。它不清 tx_frames_ 或协议版本错误计数：前者是进程级
  /// 发帧总量，后者是必须人工重启节点才能解除的 fail-closed 版本锁存。
  void clearLinkSessionState()
  {
    for (auto & counter : peer_counters_) {
      counter = PeerCounter{};
    }
    peer_lost_.fill(0);
    // 重连不能代替人工恢复；仅丢弃当前快照，保留进程级历史和待确认位。
    current_timeout_flags_ = 0;
    power_limited_ = false;
    last_link_status_time_ = rclcpp::Time(0, 0, get_clock()->get_clock_type());

    last_cmd_vel_ = geometry_msgs::msg::Twist{};
    last_gimbal_cmd_ = autoaim_msgs::msg::GimbalCmd{};
    gimbal_permit_ = false;
    fire_permit_ = false;
    last_cmd_vel_time_ = rclcpp::Time(0, 0, get_clock()->get_clock_type());
    last_gimbal_cmd_time_ = rclcpp::Time(0, 0, get_clock()->get_clock_type());
    last_gimbal_permit_time_ = rclcpp::Time(0, 0, get_clock()->get_clock_type());
    last_fire_permit_time_ = rclcpp::Time(0, 0, get_clock()->get_clock_type());

    last_shoot_state_ = protocol::ShootState{};
    has_shoot_state_ = false;
    last_shoot_state_time_ = rclcpp::Time(0, 0, get_clock()->get_clock_type());
  }

  /// 建立新的一次链路会话。旧会话的计数、反馈和命令缓存不能跨 USB 重枚举复用：
  /// 否则新会话尚未收到 B2/B4 时，gimbal/state 仍会发布旧弹速/弹量，诊断也会显示旧 yaw。
  /// `proto_version_mismatch_` **有意不重置** —— 它决定 degraded，是"这个固件的版本不对"
  /// 而不是"这次会话出过错"。刷了新固件要清它，重启节点。
  void resetLinkSession(const char * reason)
  {
    clearLinkSessionState();
    ++link_sessions_;
    RCLCPP_INFO(
      get_logger(), "Link session %lu (%s): counters, command and feedback caches cleared",
      static_cast<unsigned long>(link_sessions_), reason);
  }

  void tryReopen()
  {
    if (port_.isOpen()) {
      return;
    }
    std::string error;
    if (port_.open(device_name_, baudrate_, error)) {
      parser_.reset();
      resetLinkSession("reopen");
      RCLCPP_INFO(get_logger(), "Serial reopened: %s", device_name_.c_str());
    } else {
      RCLCPP_ERROR_THROTTLE(
        get_logger(), *get_clock(), 5000, "Serial still unavailable (%s): %s",
        device_name_.c_str(), error.c_str());
    }
  }

  double ageSeconds(const rclcpp::Time & stamp) const
  {
    if (stamp.nanoseconds() == 0) {
      return std::numeric_limits<double>::infinity();
    }
    return (now() - stamp).seconds();
  }

  bool shootStateFresh() const
  {
    return has_shoot_state_ &&
           isFresh(ageSeconds(last_shoot_state_time_), shoot_state_timeout_s_);
  }

  // ------------------------------------------------------------------
  // 下行
  // ------------------------------------------------------------------

  void enqueue(std::vector<uint8_t> frame, uint8_t header)
  {
    if (!port_.isOpen()) {
      ++tx_queue_dropped_;
      return;
    }
    tx_queue_.push_back(std::move(frame));
    // 一次 write 就把队列清空。合并规则在 SerialPort::writeFrames 里（≤63 B/次）
    std::string error;
    const auto outcome = port_.writeFrames(tx_queue_, error);
    tx_queue_.clear();

    // ⚠ tx_frames 只统计**真正交给内核**的帧。它是 peer_lost 的比对基准
    //（`updatePeerCounter` 的入参），把没写出去的帧算进去会让本地写失败冒充对端丢帧。
    tx_frames_[header] += outcome.frames_written;

    if (outcome.port_error) {
      RCLCPP_ERROR_THROTTLE(
        get_logger(), *get_clock(), 2000, "Serial write failed: %s", error.c_str());
      port_.close();
      parser_.reset();
      clearLinkSessionState();
      scheduleReopen();
      return;
    }
    if (outcome.stalled) {
      // 对端不取数。**不关端口** —— CDC 还在枚举着，重开不会让对面开始收数（见 WriteOutcome）。
      // 真正判定"电控死了"的是上行超时：它卡死时 0xB1 也停，degraded 走那条路。
      ++tx_stalled_;
      tx_bytes_dropped_ += outcome.bytes_dropped;
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 1000,
        "Serial write stalled on 0x%02X: 对端 %d ms 内未取走数据，丢弃 %zu B（累计 %lu 次）。"
        "端口保持打开，链路死活由上行超时判定。",
        header, SerialPort::kWriteBudgetMs, outcome.bytes_dropped,
        static_cast<unsigned long>(tx_stalled_));
    }
  }

  void sendChassisCmd()
  {
    protocol::ChassisCmd cmd;
    // cmd_vel 超时则发零。**帧不停发**——停发会让电控超时，那是"bridge 挂了"的语义（§7.1.1）
    if (isFresh(ageSeconds(last_cmd_vel_time_), cmd_vel_timeout_s_) &&
      finiteChassisCommand(last_cmd_vel_))
    {
      cmd.vx = static_cast<float>(last_cmd_vel_.linear.x);
      cmd.vy = static_cast<float>(last_cmd_vel_.linear.y);
      cmd.w = static_cast<float>(last_cmd_vel_.angular.z);
    }
    enqueue(protocol::encode(cmd), protocol::toByte(Header::kChassisCmd));
  }

  void sendGimbalCmd()
  {
    protocol::GimbalCmd cmd;
    if (isFresh(ageSeconds(last_gimbal_cmd_time_), gimbal_cmd_timeout_s_) &&
      finiteGimbalCommand(last_gimbal_cmd_))
    {
      cmd.yaw = last_gimbal_cmd_.yaw;
      cmd.pitch = last_gimbal_cmd_.pitch;
      cmd.gimbal_enable = last_gimbal_cmd_.control ? 1U : 0U;
      cmd.fire_request = last_gimbal_cmd_.fire_advice ? 1U : 0U;
    } else {
      // 自瞄超时或数据非有限：enable/fire 归零，但只在旧角度有限时保持 yaw/pitch。
      // 电控侧的动作是"云台保持当前位置"（§7.1），不回中——回中会大幅甩动。
      if (finiteGimbalAngles(last_gimbal_cmd_)) {
        cmd.yaw = last_gimbal_cmd_.yaw;
        cmd.pitch = last_gimbal_cmd_.pitch;
      }
    }
    enqueue(protocol::encode(cmd), protocol::toByte(Header::kGimbalCmd));
  }

  void sendDecisionCmd()
  {
    // 无条件 20 Hz 发送（协议 §7.1.1）：决策层当前不存在，若因此停发，电控会在 500 ms 后
    // fail-closed 关掉云台，现场看起来像"串口没通"。
    protocol::DecisionCmd cmd;
    cmd.gimbal_permit = resolvePermit(
      isFresh(ageSeconds(last_gimbal_permit_time_), decision_timeout_s_), gimbal_permit_,
      decision_default_permit_) ? 1U : 0U;
    cmd.fire_permit = resolvePermit(
      isFresh(ageSeconds(last_fire_permit_time_), decision_timeout_s_), fire_permit_,
      decision_default_permit_) ? 1U : 0U;
    enqueue(protocol::encode(cmd), protocol::toByte(Header::kDecisionCmd));
  }

  // ------------------------------------------------------------------
  // 上行
  // ------------------------------------------------------------------

  void pumpRead()
  {
    if (!port_.isOpen()) {
      return;
    }
    // 读泵运行在与所有 timer 共用的 executor 上。持续满 buffer 的输入必须被限制，
    // 否则噪声流或异常回环会长期占住线程，阻塞状态发布和三路下行。
    constexpr std::size_t kMaxReadCallsPerPump = 8;
    constexpr std::size_t kMaxReadBytesPerPump = 4096;
    std::array<uint8_t, 512> buffer{};
    std::size_t read_calls = 0;
    std::size_t read_bytes = 0;

    while (read_calls < kMaxReadCallsPerPump && read_bytes < kMaxReadBytesPerPump) {
      ++read_calls;
      const std::size_t capacity = std::min(buffer.size(), kMaxReadBytesPerPump - read_bytes);
      const ssize_t count = port_.read(buffer.data(), capacity);
      if (count < 0) {
        RCLCPP_ERROR_THROTTLE(
          get_logger(), *get_clock(), 2000, "Serial read failed on %s; will reopen",
          device_name_.c_str());
        port_.close();
        parser_.reset();
        clearLinkSessionState();
        scheduleReopen();
        return;
      }
      if (count == 0) {
        break;
      }
      parser_.append(buffer.data(), static_cast<std::size_t>(count));
      read_bytes += static_cast<std::size_t>(count);
      if (static_cast<std::size_t>(count) < capacity) {
        break;
      }
    }

    if (read_calls >= kMaxReadCallsPerPump || read_bytes >= kMaxReadBytesPerPump) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000,
        "Serial read budget reached on %s (%zu calls, %zu B); deferring remaining input",
        device_name_.c_str(), read_calls, read_bytes);
    }

    for (const auto & frame : parser_.parse()) {
      dispatch(frame);
    }
  }

  void dispatch(const protocol::Frame & frame)
  {
    const auto stamp = now();

    switch (frame.header) {
      case protocol::toByte(Header::kGimbalState): {
        const auto state = protocol::decodeGimbalState(frame.payload.data());
        publishGimbal(state, stamp);
        break;
      }
      case protocol::toByte(Header::kShootState): {
        last_shoot_state_ = protocol::decodeShootState(frame.payload.data());
        last_shoot_state_time_ = stamp;
        has_shoot_state_ = true;
        break;
      }
      case protocol::toByte(Header::kLinkStatus): {
        handleLinkStatus(protocol::decodeLinkStatus(frame.payload.data()), stamp);
        break;
      }
      case protocol::toByte(Header::kChassisState): {
        publishChassisState(protocol::decodeChassisState(frame.payload.data()), stamp);
        break;
      }
      default:
        // A 帧回环和预留 B0 不是上行健康证据；parser 仍会单独统计它们。
        break;
    }
  }

  void publishGimbal(const protocol::GimbalState & state, const rclcpp::Time & stamp)
  {
    // B1 只负责姿态/角度状态。serial/gimbal_joint_state 的 yaw 来源是 B4，
    // 因此不能在 B1 到达时重复发布一个可能已经过期的 B4 值。
    auto gimbal_state = autoaim_msgs::msg::GimbalState();
    gimbal_state.header.stamp = stamp;
    gimbal_state.header.frame_id = "big_yaw_link";
    // FrameParser 已拒绝非有限/零四元数；这里再显式归一化，保证所有 ROS 消费者拿到的
    // orientation 都满足 Eigen/姿态矩阵的单位四元数预期，而不把归一化责任隐含给某一个消费者。
    double norm_squared = 0.0;
    for (const float component : state.q) {
      norm_squared += static_cast<double>(component) * component;
    }
    const double norm = std::sqrt(norm_squared);
    const auto normalized_component = [norm](float component) {
      return static_cast<double>(component) / norm;
    };
    gimbal_state.orientation.w = normalized_component(state.q[0]);
    gimbal_state.orientation.x = normalized_component(state.q[1]);
    gimbal_state.orientation.y = normalized_component(state.q[2]);
    gimbal_state.orientation.z = normalized_component(state.q[3]);
    gimbal_state.yaw = state.yaw;
    gimbal_state.pitch = state.pitch;
    gimbal_state.yaw_vel = 0.0F;    // 协议不传角速度；自瞄自己差分
    gimbal_state.pitch_vel = 0.0F;
    if (has_shoot_state_) {
      // B2 没有独立有效性位。超过主机侧 freshness budget 后，不把旧弹速继续
      // 冒充当前测量；bullet_count 保留最后观测值供诊断，b2_stale 会进入 status。
      gimbal_state.bullet_speed = shootStateFresh() ? last_shoot_state_.bullet_speed : 0.0F;
      gimbal_state.bullet_count = last_shoot_state_.bullet_count;
    }
    gimbal_state_pub_->publish(gimbal_state);
  }

  void publishChassisState(const protocol::ChassisState & state, const rclcpp::Time & stamp)
  {
    power_limited_ = (state.flags & 0x01U) != 0U;

    // B4 是 serial/gimbal_joint_state 的唯一来源。按 B4 到达频率发布，避免 B1 高频
    // 重发陈旧 yaw_odom 让下游误以为反馈仍然新鲜。
    auto joint_state = sensor_msgs::msg::JointState();
    joint_state.header.stamp = stamp;
    joint_state.header.frame_id = "big_yaw_link";
    joint_state.name.push_back("big_yaw_joint");
    joint_state.position.push_back(state.yaw_odom);
    joint_state.velocity.push_back(0.0);
    joint_state.effort.push_back(0.0);
    joint_state_pub_->publish(joint_state);

    // 底盘系原始值：给决策与诊断
    auto chassis = geometry_msgs::msg::Twist();
    chassis.linear.x = state.vx;
    chassis.linear.y = state.vy;
    chassis.angular.z = state.w;
    chassis_state_pub_->publish(chassis);

    if (!publish_gimbal_frame_feedback_) {
      return;
    }
    // 云台系反变换：**只进诊断话题**（协议 §6.6.1 ③）。
    // 严禁被 cmd_vel_adapter / safety_gate / Nav2 订阅——那会把底盘朝向暴露给导航链，
    // 破坏 fake_yaw 架构刻意维持的"导航对底盘朝向无感知"。
    const auto rotated = chassisToGimbalFrame(state.vx, state.vy, state.yaw_odom);
    auto feedback = geometry_msgs::msg::Twist();
    feedback.linear.x = rotated.vx;
    feedback.linear.y = rotated.vy;
    feedback.angular.z = state.w;  // w 在两个系里数值相同
    chassis_feedback_gimbal_pub_->publish(feedback);
    (void)stamp;
  }

  void handleLinkStatus(const protocol::LinkStatus & status, const rclcpp::Time & stamp)
  {
    if (status.proto_version != protocol::kProtoVersion) {
      last_link_status_time_ = rclcpp::Time(0, 0, get_clock()->get_clock_type());
      ++proto_version_mismatch_;
      RCLCPP_ERROR_THROTTLE(
        get_logger(), *get_clock(), 5000,
        "Protocol version mismatch: firmware says %u, this build expects %u. "
        "Refusing to trust field layout; bridge stays degraded.",
        static_cast<unsigned>(status.proto_version),
        static_cast<unsigned>(protocol::kProtoVersion));
      return;  // 版本不符时不采信任何字段（布局可能整体错位）
    }

    // 只有通过协议版本校验的 B3 才能作为链路健康心跳。A 帧回环、B1/B2/B4 单独存在
    // 都不足以证明电控侧的状态字段布局可用。
    last_link_status_time_ = stamp;
    constexpr uint8_t kKnownTimeoutFlags = 0x07U;
    current_timeout_flags_ = status.timeout_flags;
    history_timeout_flags_ |= current_timeout_flags_;
    timeout_flags_ |= static_cast<uint8_t>(current_timeout_flags_ & kKnownTimeoutFlags);
    const uint8_t invalid_flags = static_cast<uint8_t>(current_timeout_flags_ & ~kKnownTimeoutFlags);
    if (invalid_flags != 0U) {
      invalid_timeout_flags_ |= invalid_flags;
      RCLCPP_ERROR_THROTTLE(
        get_logger(), *get_clock(), 5000,
        "LinkStatus timeout_flags contains reserved bits: %s; bridge stays degraded",
        hexByte(invalid_flags).c_str());
    }

    // 对端丢帧（协议 §6.6 / §9）。全部四个要点都在 `updatePeerCounter` 里，含注释：
    //  ① uint16 回绕展开  ② 总量之差而非逐区间截断累加  ③ 滞后一个区间消掉在途帧
    //  ④ 对端计数器重启检测 —— 少了它，电控复位后丢帧数会**永久变绿**
    const std::array<uint8_t, 3> downlink{{protocol::toByte(Header::kChassisCmd),
      protocol::toByte(Header::kGimbalCmd), protocol::toByte(Header::kDecisionCmd)}};
    const std::array<uint16_t, 3> peer_raw{
      {status.rx_count_a1, status.rx_count_a2, status.rx_count_a3}};

    for (std::size_t i = 0; i < 3; ++i) {
      const bool had_baseline = peer_counters_[i].has_baseline;
      const auto update =
        updatePeerCounter(peer_counters_[i], peer_raw[i], tx_frames_[downlink[i]]);
      peer_lost_[i] = update.lost;
      if (update.rebaselined && had_baseline) {
        ++peer_counter_resets_;
        RCLCPP_WARN_THROTTLE(
          get_logger(), *get_clock(), 5000,
          "Peer rx_count[0x%02X] 倒退到 %u（收到的比我们发出的还多）—— 电控计数器重启？"
          "已重建基线，peer_lost_a%zu 从 0 重新计。",
          downlink[i], static_cast<unsigned>(peer_raw[i]), i + 1);
      }
    }

  }

  // ------------------------------------------------------------------
  // 状态与诊断
  // ------------------------------------------------------------------

  void publishStatus()
  {
    auto status = sentry_interfaces::msg::BridgeStatus();
    status.header.stamp = now();
    status.header.frame_id = "big_yaw_link";

    if (!realSerialRequested()) {
      status.mode = status.MODE_MOCK;
      // mock 只表示 ROS 节点可以运行，不代表任何真实电控链路健康；实车 safety_gate
      // 必须不能因为 mock 进程持续发布状态就放行速度。
      status.online = false;
      status.degraded = true;
      status.diagnostic = "mock serial active (no physical link)";
      bridge_status_pub_->publish(status);
      health_state_pub_->publish(sentry_interfaces::makeHealthState(
        status.header, sentry_interfaces::msg::HealthState::COMPONENT_BRIDGE,
        false, true, sentry_interfaces::msg::HealthState::MOCK_LINK, status.diagnostic));
      return;
    }

    status.mode = status.MODE_SERIAL;
    const bool link_status_fresh =
      isFresh(ageSeconds(last_link_status_time_), uplink_timeout_s_);
    // 只有通过协议版本校验的 B3 才能证明电控侧状态布局和心跳仍然有效；B1/B2/B4
    // 以及任何回环帧都不能单独刷新在线状态。
    status.online = port_.isOpen() && link_status_fresh && proto_version_mismatch_ == 0;
    // 当前故障消失不自动恢复运动：上位机待确认位由 reset_link_status 清除。
    // 历史位只作诊断，不参与许可，也不会因人工确认而消失。
    status.degraded = !status.online || timeout_flags_ != 0U || invalid_timeout_flags_ != 0U;

    const auto & counters = parser_.counters();
    const bool b2_stale = !shootStateFresh();
    std::string diagnostic;
    if (!port_.isOpen()) {
      diagnostic = "port closed (" + device_name_ + ")";
    } else if (proto_version_mismatch_ > 0) {
      diagnostic = "proto_version mismatch";
    } else if (!link_status_fresh) {
      diagnostic = "no valid B3 link status";
    } else if (invalid_timeout_flags_ != 0U) {
      diagnostic = "invalid timeout_flags " + hexByte(invalid_timeout_flags_);
    } else if (timeout_flags_ != 0U) {
      diagnostic = "lower command timeout flags";
    } else {
      diagnostic = "ok";
    }
    diagnostic += " | rx b1=" +
      std::to_string(counters.rx_frames[protocol::toByte(Header::kGimbalState)]) +
      " b4=" + std::to_string(counters.rx_frames[protocol::toByte(Header::kChassisState)]) +
      " | slides=" + std::to_string(counters.parser_slides) +
      " crc_fail=" + std::to_string(counters.crc_failures) +
      " invalid_payload=" + std::to_string(counters.invalid_payloads) +
      " len_mismatch=" + std::to_string(counters.length_mismatches) +
      " unknown=" + std::to_string(counters.unknown_headers) +
      " overflow=" + std::to_string(counters.parser_overflows) +
      " | tx_drop=" + std::to_string(tx_queue_dropped_) +
      " tx_stall=" + std::to_string(tx_stalled_) +
      "(" + std::to_string(tx_bytes_dropped_) + "B)" +
      " peer_lost=" + std::to_string(peer_lost_[0]) + "/" + std::to_string(peer_lost_[1]) +
      "/" + std::to_string(peer_lost_[2]) +
      // peer_reset != 0 时 peer_lost 是"自上次重建基线以来"，不是全程累计
      " peer_reset=" + std::to_string(peer_counter_resets_) +
      " sessions=" + std::to_string(link_sessions_) +
      " | current_timeout_flags=" + hexByte(current_timeout_flags_) +
      " history_timeout_flags=" + hexByte(history_timeout_flags_) +
      " | timeout_flags=" + hexByte(timeout_flags_) +
      " invalid_timeout_flags=" + hexByte(invalid_timeout_flags_);
    if (power_limited_) {
      diagnostic += " | POWER_LIMITED";
    }
    if (b2_stale) {
      // B2/B1 是自瞄后续状态，不参与导航 online/degraded 判定；这里只提供可观测性。
      diagnostic += " | b2_stale";
    }
    status.diagnostic = diagnostic;
    bridge_status_pub_->publish(status);
    using State = sentry_interfaces::msg::HealthState;
    uint32_t flags = 0;
    if (!port_.isOpen()) {flags |= State::PORT_CLOSED;}
    if (proto_version_mismatch_ > 0) {flags |= State::PROTOCOL_MISMATCH;}
    if (!link_status_fresh) {flags |= State::LINK_TIMEOUT;}
    if (invalid_timeout_flags_ != 0U) {flags |= State::INPUT_INVALID;}
    if (timeout_flags_ != 0U) {flags |= State::LOWER_COMMAND_TIMEOUT;}
    health_state_pub_->publish(sentry_interfaces::makeHealthState(
      status.header, State::COMPONENT_BRIDGE, status.online && !status.degraded,
      status.degraded, flags, status.diagnostic));
  }

  void publishMockGimbal()
  {
    const auto stamp = now();
    auto joint_state = sensor_msgs::msg::JointState();
    joint_state.header.stamp = stamp;
    joint_state.header.frame_id = "big_yaw_link";
    joint_state.name.push_back("big_yaw_joint");
    joint_state.position.push_back(0.0);
    joint_state.velocity.push_back(0.0);
    joint_state.effort.push_back(0.0);
    joint_state_pub_->publish(joint_state);

    auto gimbal_state = autoaim_msgs::msg::GimbalState();
    gimbal_state.header.stamp = stamp;
    gimbal_state.header.frame_id = "big_yaw_link";
    gimbal_state.orientation.w = 1.0;
    gimbal_state_pub_->publish(gimbal_state);
  }

  // 参数
  bool use_serial_{false};
  bool mock_serial_{true};
  bool decision_default_permit_{false};
  bool publish_gimbal_frame_feedback_{true};
  int baudrate_{115200};
  double status_rate_hz_{20.0};
  double gimbal_rate_hz_{100.0};
  double chassis_tx_rate_hz_{50.0};
  double gimbal_tx_rate_hz_{100.0};
  double decision_tx_rate_hz_{20.0};
  double cmd_vel_timeout_s_{0.2};
  double gimbal_cmd_timeout_s_{0.2};
  double decision_timeout_s_{0.5};
  double uplink_timeout_s_{0.5};
  double shoot_state_timeout_s_{0.5};
  std::string device_name_;

  // 下行缓存
  geometry_msgs::msg::Twist last_cmd_vel_;
  autoaim_msgs::msg::GimbalCmd last_gimbal_cmd_;
  bool gimbal_permit_{false};
  bool fire_permit_{false};
  rclcpp::Time last_cmd_vel_time_{0, 0, RCL_ROS_TIME};
  rclcpp::Time last_gimbal_cmd_time_{0, 0, RCL_ROS_TIME};
  rclcpp::Time last_gimbal_permit_time_{0, 0, RCL_ROS_TIME};
  rclcpp::Time last_fire_permit_time_{0, 0, RCL_ROS_TIME};

  // 上行缓存
  rclcpp::Time last_link_status_time_{0, 0, RCL_ROS_TIME};
  rclcpp::Time last_shoot_state_time_{0, 0, RCL_ROS_TIME};
  protocol::ShootState last_shoot_state_;
  bool has_shoot_state_{false};
  bool power_limited_{false};

  // 计数器（协议 §9）
  std::array<uint64_t, 256> tx_frames_{};  // 只计真正写入 fd 的帧，见 enqueue
  uint64_t tx_queue_dropped_{0};
  uint64_t tx_stalled_{0};           // 写预算耗尽放弃的次数（对端不取数）
  uint64_t tx_bytes_dropped_{0};     // 放弃时未写出的字节累计
  uint64_t proto_version_mismatch_{0};
  uint64_t peer_counter_resets_{0};  // 对端计数器倒退（电控复位）被检出的次数
  uint64_t link_sessions_{0};        // 串口重开次数
  // 索引 0/1/2 对应下行 0xA1/0xA2/0xA3
  std::array<PeerCounter, 3> peer_counters_{};
  std::array<uint64_t, 3> peer_lost_{};  // 自基线以来的丢帧总量
  uint8_t current_timeout_flags_{0};  // 最新 B3 快照，只有心跳新鲜时有效
  uint8_t history_timeout_flags_{0};  // 本进程观测到的历史，跨重连/人工确认保留
  uint8_t timeout_flags_{0};          // 已知故障的待人工确认位
  uint8_t invalid_timeout_flags_{0};  // B3 保留位：协议违规，锁存为 degraded

  SerialPort port_;
  protocol::FrameParser parser_;
  std::vector<std::vector<uint8_t>> tx_queue_;

  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_sub_;
  rclcpp::Subscription<autoaim_msgs::msg::GimbalCmd>::SharedPtr gimbal_cmd_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr gimbal_permit_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr fire_permit_sub_;
  rclcpp::Publisher<sentry_interfaces::msg::BridgeStatus>::SharedPtr bridge_status_pub_;
  rclcpp::Publisher<sentry_interfaces::msg::HealthState>::SharedPtr health_state_pub_;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr joint_state_pub_;
  rclcpp::Publisher<autoaim_msgs::msg::GimbalState>::SharedPtr gimbal_state_pub_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr chassis_state_pub_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr chassis_feedback_gimbal_pub_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr reset_link_status_service_;
  rclcpp::TimerBase::SharedPtr status_timer_;
  rclcpp::TimerBase::SharedPtr gimbal_timer_;
  rclcpp::TimerBase::SharedPtr read_timer_;
  rclcpp::TimerBase::SharedPtr chassis_tx_timer_;
  rclcpp::TimerBase::SharedPtr gimbal_tx_timer_;
  rclcpp::TimerBase::SharedPtr decision_tx_timer_;
  rclcpp::TimerBase::SharedPtr reopen_timer_;
};

}  // namespace sentry_bridge

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<sentry_bridge::SentryBridgeNode>(rclcpp::NodeOptions()));
  rclcpp::shutdown();
  return 0;
}
