#include <memory>
#include <string>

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

    const auto period = std::chrono::duration<double>(1.0 / status_rate_hz_);
    status_timer_ = create_wall_timer(
      std::chrono::duration_cast<std::chrono::nanoseconds>(period),
      std::bind(&SentryBridgeNode::publish_mock_outputs, this));

    if (use_serial_ && !mock_serial_) {
      RCLCPP_WARN(
        get_logger(),
        "Real serial mode requested for %s, but protocol I/O is not enabled in phase 1",
        device_name_.c_str());
    } else {
      RCLCPP_INFO(get_logger(), "Mock serial bridge active; no serial port will be opened");
    }
  }

private:
  void publish_mock_outputs()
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

    auto joint_state = sensor_msgs::msg::JointState();
    joint_state.header.stamp = status.header.stamp;
    joint_state.header.frame_id = "big_yaw_link";
    joint_state.name.push_back("big_yaw_joint");
    joint_state.position.push_back(0.0);
    joint_state.velocity.push_back(0.0);
    joint_state.effort.push_back(0.0);
    joint_state_pub_->publish(joint_state);

    (void)last_cmd_vel_;
    (void)received_cmd_vel_;
  }

  bool use_serial_{false};
  bool mock_serial_{true};
  bool received_cmd_vel_{false};
  double status_rate_hz_{20.0};
  std::string device_name_;
  geometry_msgs::msg::Twist last_cmd_vel_;

  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_sub_;
  rclcpp::Publisher<sentry_interfaces::msg::BridgeStatus>::SharedPtr bridge_status_pub_;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr joint_state_pub_;
  rclcpp::TimerBase::SharedPtr status_timer_;
};

}  // namespace sentry_bridge

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<sentry_bridge::SentryBridgeNode>(rclcpp::NodeOptions()));
  rclcpp::shutdown();
  return 0;
}
