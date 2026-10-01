#ifndef SENTRY_FRAME_ADAPTER__CMD_VEL_ADAPTER_NODE_HPP_
#define SENTRY_FRAME_ADAPTER__CMD_VEL_ADAPTER_NODE_HPP_

#include <cstdint>
#include <memory>
#include <string>

#include "geometry_msgs/msg/twist.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sentry_interfaces/health_state.hpp"
#include "sentry_interfaces/msg/tf_contract_status.hpp"
#include "std_msgs/msg/float64.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"

namespace sentry_frame_adapter
{

/// V1 cmd_vel_adapter：把 Nav2 在 fake_yaw_base 语义下的速度旋到 big_yaw_link。
/// yaw 来源只允许来自 TF(fake_yaw_base -> big_yaw_link)，不再订阅 serial/gimbal_joint_state。
class CmdVelAdapterNode : public rclcpp::Node
{
public:
  explicit CmdVelAdapterNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

private:
  void cmdVelCallback(const geometry_msgs::msg::Twist::SharedPtr msg);
  void cmdSpinCallback(const std_msgs::msg::Float64::SharedPtr msg);
  void publishCurrentCommand();
  void publishStatus(bool tf_available, bool tf_fresh, bool cmd_vel_fresh);
  void resetAfterClockRewind();
  bool lookupYaw(double & yaw_rad, rclcpp::Time & tf_stamp);

  std::string source_frame_;
  std::string target_frame_;
  double cmd_vel_timeout_s_{0.5};
  double spin_timeout_s_{0.2};
  double tf_timeout_s_{0.5};
  double cmd_spin_rad_s_{0.0};
  geometry_msgs::msg::Twist latest_cmd_vel_;
  rclcpp::Time last_cmd_vel_time_;
  rclcpp::Time last_cmd_spin_time_;
  int64_t last_clock_time_ns_{0};
  bool has_clock_sample_{false};

  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_sub_;
  rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr cmd_spin_sub_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_pub_;
  rclcpp::Publisher<sentry_interfaces::msg::TfContractStatus>::SharedPtr status_pub_;
  rclcpp::Publisher<sentry_interfaces::msg::HealthState>::SharedPtr health_state_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
};

}  // namespace sentry_frame_adapter

#endif  // SENTRY_FRAME_ADAPTER__CMD_VEL_ADAPTER_NODE_HPP_
