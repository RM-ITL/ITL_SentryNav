#ifndef SENTRY_FRAME_ADAPTER__SAFETY_GATE_NODE_HPP_
#define SENTRY_FRAME_ADAPTER__SAFETY_GATE_NODE_HPP_

#include <cstdint>
#include <memory>
#include <string>

#include "geometry_msgs/msg/twist.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sentry_frame_adapter/safety_gate.hpp"
#include "sentry_interfaces/msg/bridge_status.hpp"
#include "sentry_interfaces/msg/sensor_health.hpp"
#include "sentry_interfaces/msg/tf_contract_status.hpp"

namespace sentry_frame_adapter
{

/// 最终速度许可门。四路 health/status 此前全仓零订阅，本节点是它们的第一个消费者。
///
/// 位置：**cmd_vel_adapter 之后**、下游执行器之前。放在之前的话 /cmd_spin 注入的
/// angular.z 会绕过本门 —— cmd_vel_adapter 是 cmd_spin 的汇入点，门必须在它下游才能
/// 覆盖全部速度分量。红线 4 不受影响：本节点只做零/透传，不做任何坐标旋转。
class SafetyGateNode final : public rclcpp::Node
{
public:
  explicit SafetyGateNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

private:
  void onCmdVel(geometry_msgs::msg::Twist::ConstSharedPtr msg);
  void onTick();
  void resetAfterClockRewind();
  /// 记录一路源的到达时刻与自报健康。
  void observe(const std::string & name, bool healthy);

  struct SourceState
  {
    bool required{true};
    bool received_any{false};
    bool reported_healthy{false};
    rclcpp::Time last_stamp;
  };

  SourceState sensor_;
  SourceState localization_;
  SourceState frame_;
  SourceState bridge_;

  double health_timeout_s_{1.0};
  double cmd_vel_timeout_s_{0.5};
  double recovery_hold_s_{0.5};
  bool enabled_{true};

  geometry_msgs::msg::Twist latest_cmd_vel_;
  rclcpp::Time last_cmd_vel_time_;
  RecoveryHoldState recovery_;
  int64_t last_clock_time_ns_{0};
  bool has_clock_sample_{false};
  bool last_allow_{false};
  bool logged_once_{false};

  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_sub_;
  rclcpp::Subscription<sentry_interfaces::msg::SensorHealth>::SharedPtr sensor_sub_;
  rclcpp::Subscription<sentry_interfaces::msg::SensorHealth>::SharedPtr localization_sub_;
  rclcpp::Subscription<sentry_interfaces::msg::TfContractStatus>::SharedPtr frame_sub_;
  rclcpp::Subscription<sentry_interfaces::msg::BridgeStatus>::SharedPtr bridge_sub_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_pub_;
  rclcpp::Publisher<sentry_interfaces::msg::SensorHealth>::SharedPtr status_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace sentry_frame_adapter

#endif  // SENTRY_FRAME_ADAPTER__SAFETY_GATE_NODE_HPP_
