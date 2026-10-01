#ifndef SENTRY_LOCALIZATION__POSE_ADAPTER_NODE_HPP_
#define SENTRY_LOCALIZATION__POSE_ADAPTER_NODE_HPP_

#include <cstdint>
#include <memory>
#include <string>

#include "geometry_msgs/msg/transform_stamped.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sentry_interfaces/health_state.hpp"
#include "sentry_interfaces/msg/sensor_health.hpp"
#include "sentry_localization/divergence_detector.hpp"
#include "std_srvs/srv/trigger.hpp"
#include "tf2/LinearMath/Transform.h"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_broadcaster.h"
#include "tf2_ros/transform_listener.h"

namespace sentry_localization
{

/// pose_adapter：从 Point-LIO odometry 反推大 yaw 轴心位姿 + 锁 yaw，
/// 发布 odom->fake_yaw_base / fake_yaw_base->big_yaw_link 两条 TF + /odom。
/// 是 odom 链动态 TF 的唯一 owner（不读电控 encoder，不依赖 LIO 原生 TF）。
class PoseAdapterNode : public rclcpp::Node
{
public:
  explicit PoseAdapterNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

private:
  void onOdom(nav_msgs::msg::Odometry::ConstSharedPtr msg);
  bool ensureExtrinsic();
  void onHealthTick();
  void publishHealth(bool healthy, const std::string & diagnostic, uint32_t flags);
  void resetAfterClockRewind();
  void onResetDivergence(
    const std::shared_ptr<std_srvs::srv::Trigger::Request> request,
    std::shared_ptr<std_srvs::srv::Trigger::Response> response);

  // 参数
  std::string input_odom_topic_;
  std::string output_odom_topic_;
  std::string health_topic_;
  std::string odom_frame_;
  std::string fake_base_frame_;
  std::string big_yaw_frame_;
  std::string lio_body_frame_;
  std::string expected_lio_parent_frame_id_;
  std::string expected_lio_child_frame_id_;
  double lio_timeout_s_{0.5};
  double z_offset_{0.20};

  // 状态
  bool extrinsic_ready_{false};
  tf2::Transform liobody_to_big_;
  bool yaw_init_locked_{false};
  double yaw_init_{0.0};
  bool received_any_{false};
  bool input_frames_valid_{false};
  std::string input_frame_diagnostic_;
  rclcpp::Time last_odom_time_;
  int64_t last_clock_time_ns_{0};
  bool has_clock_sample_{false};
  DivergenceDetector divergence_;
  /// 是否启用锁存。检测器本身不暴露这个配置，但节点侧要用它决定"跨回拨保留锁存"
  /// 这套说辞成不成立 —— 非锁存模式下根本没有锁存可保留，那些日志与诊断会误导。
  bool divergence_latch_enabled_{true};
  /// 锁存跨过一次时钟回拨后置位。只影响健康诊断文本：让运维能区分
  /// "本纪元正在发散" 与 "上一纪元锁存至今未解除"，后者只能由显式复位清掉。
  bool divergence_latched_across_rewind_{false};

  // ROS
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
  rclcpp::Publisher<sentry_interfaces::msg::SensorHealth>::SharedPtr health_pub_;
  rclcpp::Publisher<sentry_interfaces::msg::HealthState>::SharedPtr health_state_pub_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr reset_divergence_srv_;
  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
  rclcpp::TimerBase::SharedPtr health_timer_;
};

}  // namespace sentry_localization

#endif  // SENTRY_LOCALIZATION__POSE_ADAPTER_NODE_HPP_
