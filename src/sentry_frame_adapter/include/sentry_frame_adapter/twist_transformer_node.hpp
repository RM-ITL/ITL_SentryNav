#ifndef SENTRY_FRAME_ADAPTER__TWIST_TRANSFORMER_NODE_HPP_
#define SENTRY_FRAME_ADAPTER__TWIST_TRANSFORMER_NODE_HPP_

#include <string>

#include "geometry_msgs/msg/twist.hpp"
#include "nav_msgs/msg/path.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "sentry_interfaces/msg/tf_contract_status.hpp"
#include "std_msgs/msg/float64.hpp"

namespace sentry_frame_adapter
{

class TwistTransformerNode : public rclcpp::Node
{
public:
  explicit TwistTransformerNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

private:
  void cmdVelCallback(const geometry_msgs::msg::Twist::SharedPtr msg);
  void cmdSpinCallback(const std_msgs::msg::Float64::SharedPtr msg);
  void jointStateCallback(const sensor_msgs::msg::JointState::SharedPtr msg);
  void localPlanCallback(const nav_msgs::msg::Path::SharedPtr msg);
  void publishCurrentCommand();
  void publishStatus(bool joint_fresh, bool controller_fresh);
  bool updateYawFromJointState(const sensor_msgs::msg::JointState & msg);

  std::string joint_name_;
  std::string source_frame_;
  std::string target_frame_;
  double joint_state_timeout_s_{0.2};
  double controller_timeout_s_{0.5};
  double cmd_vel_timeout_s_{0.2};
  double spin_timeout_s_{0.2};
  double yaw_rad_{0.0};
  double cmd_spin_rad_s_{0.0};
  geometry_msgs::msg::Twist latest_cmd_vel_;
  rclcpp::Time last_joint_state_time_;
  rclcpp::Time last_controller_time_;
  rclcpp::Time last_cmd_vel_time_;
  rclcpp::Time last_cmd_spin_time_;

  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_sub_;
  rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr cmd_spin_sub_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_state_sub_;
  rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr local_plan_sub_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_pub_;
  rclcpp::Publisher<sentry_interfaces::msg::TfContractStatus>::SharedPtr status_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace sentry_frame_adapter

#endif  // SENTRY_FRAME_ADAPTER__TWIST_TRANSFORMER_NODE_HPP_
