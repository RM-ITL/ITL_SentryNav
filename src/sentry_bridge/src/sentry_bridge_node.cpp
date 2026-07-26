#include <memory>
#include <string>

#include <autoaim_msgs/msg/gimbal_state.hpp>
#include <autoaim_msgs/msg/sentry_cmd.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <sentry_interfaces/msg/bridge_status.hpp>

namespace sentry_bridge
{

class SentryBridgeNode final : public rclcpp::Node
{
public:
  explicit SentryBridgeNode(const rclcpp::NodeOptions & options)
  : Node("sentry_bridge", options)
  {
    use_serial_ = declare_parameter<bool>("use_serial", false);
    mock_serial_ = declare_parameter<bool>("mock_serial", true);
    device_name_ = declare_parameter<std::string>("device_name", "/dev/ttyACM0");
    status_rate_hz_ = declare_parameter<double>("status_rate_hz", 20.0);
    gimbal_rate_hz_ = declare_parameter<double>("gimbal_rate_hz", 100.0);

    cmd_vel_sub_ = create_subscription<geometry_msgs::msg::Twist>(
      "cmd_vel", 10,
      [this](geometry_msgs::msg::Twist::SharedPtr msg) {
        last_cmd_vel_ = *msg;
        received_cmd_vel_ = true;
      });

    bridge_status_pub_ = create_publisher<sentry_interfaces::msg::BridgeStatus>(
      "sentry_bridge/status", 10);
    joint_state_pub_ = create_publisher<sensor_msgs::msg::JointState>(
      "serial/gimbal_joint_state", 10);
    gimbal_state_pub_ = create_publisher<autoaim_msgs::msg::GimbalState>("gimbal/state", 10);
    sentry_cmd_pub_ = create_publisher<autoaim_msgs::msg::SentryCmd>("sentry_cmd", 10);

    const auto status_period = std::chrono::duration<double>(1.0 / status_rate_hz_);
    status_timer_ = create_wall_timer(
      std::chrono::duration_cast<std::chrono::nanoseconds>(status_period),
      std::bind(&SentryBridgeNode::publish_mock_status, this));

    const auto gimbal_period = std::chrono::duration<double>(1.0 / gimbal_rate_hz_);
    gimbal_timer_ = create_wall_timer(
      std::chrono::duration_cast<std::chrono::nanoseconds>(gimbal_period),
      std::bind(&SentryBridgeNode::publish_mock_gimbal, this));

    if (use_serial_ && !mock_serial_) {
      // 提到 ERROR 并周期重复：这条日志决定"车到底会不会动"。原先只在启动时打一条
      // WARN，会被 Nav2/Point-LIO 的启动日志淹没，现场容易误以为真串口已经在工作，
      // 而实际上 cmd_vel 被丢弃、没有任何字节下发。BridgeStatus 里已同步
      // online=false / degraded=true，但目前没有任何节点消费该状态（无 safety gate），
      // 因此日志是唯一的现场提示手段。
      RCLCPP_ERROR(
        get_logger(),
        "Real serial mode requested for %s, but this bridge has NO serial I/O implemented. "
        "cmd_vel is received and discarded; nothing is sent to the chassis. "
        "Real serial lands in S2.F.",
        device_name_.c_str());
      serial_unimplemented_timer_ = create_wall_timer(std::chrono::seconds(5), [this]() {
        RCLCPP_ERROR(
          get_logger(),
          "sentry_bridge still has no serial I/O: no velocity is reaching the chassis.");
      });
    } else {
      RCLCPP_INFO(get_logger(), "Mock serial bridge active; no serial port will be opened");
    }
  }

private:
  void publish_mock_status()
  {
    auto status = sentry_interfaces::msg::BridgeStatus();
    status.header.stamp = now();
    status.header.frame_id = "big_yaw_link";

    const bool real_serial_requested = use_serial_ && !mock_serial_;
    status.mode = real_serial_requested ? status.MODE_SERIAL : status.MODE_MOCK;
    status.online = !real_serial_requested;
    status.degraded = real_serial_requested;
    status.diagnostic = real_serial_requested ?
      "real serial protocol disabled by default" : "mock serial active";
    bridge_status_pub_->publish(status);

    auto sentry_cmd = autoaim_msgs::msg::SentryCmd();
    sentry_cmd.start_nav = false;
    sentry_cmd.low_health = false;
    sentry_cmd.resupply_done = false;
    sentry_cmd.die_flag = false;
    sentry_cmd_pub_->publish(sentry_cmd);

    (void)last_cmd_vel_;
    (void)received_cmd_vel_;
  }

  void publish_mock_gimbal()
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
    gimbal_state.yaw = 0.0F;
    gimbal_state.pitch = 0.0F;
    gimbal_state.yaw_vel = 0.0F;
    gimbal_state.pitch_vel = 0.0F;
    gimbal_state.bullet_speed = 0.0F;
    gimbal_state.bullet_count = 0U;
    gimbal_state.orientation.w = 1.0;
    gimbal_state.orientation.x = 0.0;
    gimbal_state.orientation.y = 0.0;
    gimbal_state.orientation.z = 0.0;
    gimbal_state_pub_->publish(gimbal_state);
  }

  bool use_serial_{false};
  bool mock_serial_{true};
  bool received_cmd_vel_{false};
  double status_rate_hz_{20.0};
  double gimbal_rate_hz_{100.0};
  std::string device_name_;
  geometry_msgs::msg::Twist last_cmd_vel_;

  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_sub_;
  rclcpp::Publisher<sentry_interfaces::msg::BridgeStatus>::SharedPtr bridge_status_pub_;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr joint_state_pub_;
  rclcpp::Publisher<autoaim_msgs::msg::GimbalState>::SharedPtr gimbal_state_pub_;
  rclcpp::Publisher<autoaim_msgs::msg::SentryCmd>::SharedPtr sentry_cmd_pub_;
  rclcpp::TimerBase::SharedPtr status_timer_;
  rclcpp::TimerBase::SharedPtr gimbal_timer_;
  rclcpp::TimerBase::SharedPtr serial_unimplemented_timer_;
};

}  // namespace sentry_bridge

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<sentry_bridge::SentryBridgeNode>(rclcpp::NodeOptions()));
  rclcpp::shutdown();
  return 0;
}
