#ifndef SENTRY_FRAME_ADAPTER__SAFETY_GATE_NODE_HPP_
#define SENTRY_FRAME_ADAPTER__SAFETY_GATE_NODE_HPP_

#include <cstdint>
#include <memory>
#include <string>

#include "geometry_msgs/msg/twist.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "sentry_frame_adapter/safety_gate.hpp"
#include "sentry_interfaces/msg/bridge_status.hpp"
#include "sentry_interfaces/msg/sensor_health.hpp"
#include "sentry_interfaces/msg/terrain_cloud_status.hpp"
#include "sentry_interfaces/msg/terrain_consumer_status.hpp"
#include "sentry_interfaces/msg/tf_contract_status.hpp"

namespace sentry_frame_adapter
{

/// 最终速度许可门。四路 health/status 此前全仓零订阅，本节点是它们的第一个消费者。
///
/// 位置：**cmd_vel_adapter 之后**、下游执行器之前。放在之前的话 /cmd_spin 注入的
/// angular.z 会绕过本门 —— cmd_vel_adapter 是 cmd_spin 的汇入点，门必须在它下游才能
/// 覆盖全部速度分量。本节点检查健康、障碍来源并限制速度，不做坐标旋转。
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

  struct TerrainState
  {
    SourceState source;
    rclcpp::Time measurement_stamp;
    // A 批（task-2026-09-14-near-cloud-software.md §3 A1.9）：状态与数据按同一处理帧配对。
    bool status_received{false};
    bool status_ground_valid{false};
    bool status_output_valid{false};
    bool status_generation_seen{false};
    uint32_t status_generation{0};
    rclcpp::Time status_stamp;
    rclcpp::Time status_arrival;
    int64_t status_valid_until_ns{0};
    bool pending_cloud_received{false};
    std_msgs::msg::Header pending_cloud_header;
    rclcpp::Time pending_cloud_arrival;
    std::shared_ptr<sentry_interfaces::msg::TerrainCloudStatus> pending_status;
    rclcpp::Time pending_status_arrival;
  };
  void observeTerrain(TerrainState & state, const sensor_msgs::msg::PointCloud2 & msg);
  void pairTerrain(TerrainState & state);
  /// 状态与数据同帧配对检查；代次变化后要求新的匹配对。
  void observeTerrainStatus(
    TerrainState & state, const sentry_interfaces::msg::TerrainCloudStatus & msg,
    const char * expected_source);
  /// 状态门判定：未配对/过期/地面失效/输出暂停均不可用。
  bool terrainStatusPermits(const TerrainState & state, const rclcpp::Time & stamp_now) const;

  struct ConsumerState
  {
    SourceState source;
    sentry_interfaces::msg::TerrainConsumerStatus message;
  };
  ConsumerState local_consumer_, global_consumer_;
  bool require_terrain_consumers_{false};
  void observeConsumer(
    ConsumerState & state, const sentry_interfaces::msg::TerrainConsumerStatus & msg,
    const std::string & expected);

  SourceState sensor_;
  SourceState localization_;
  SourceState frame_;
  SourceState bridge_;
  TerrainState terrain_local_;
  TerrainState terrain_extended_;

  double health_timeout_s_{1.0};
  double cmd_vel_timeout_s_{0.5};
  double recovery_hold_s_{0.5};
  bool enabled_{true};
  bool require_terrain_{false};
  double terrain_timeout_s_{0.3};
  std::string terrain_frame_{"odom"};
  // A 批：启用后 terrain 状态未配对/地面失效/输出暂停时关闭许可（shadow 模式忽略）。
  bool require_terrain_status_{false};
  // -1 表示不附加速度上限；0 表示该类速度必须归零。
  double max_planar_speed_mps_{-1.0};
  double max_angular_speed_radps_{-1.0};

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
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr terrain_local_sub_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr terrain_extended_sub_;
  rclcpp::Subscription<sentry_interfaces::msg::TerrainCloudStatus>::SharedPtr
    terrain_local_status_sub_;
  rclcpp::Subscription<sentry_interfaces::msg::TerrainCloudStatus>::SharedPtr
    terrain_extended_status_sub_;
  rclcpp::Subscription<sentry_interfaces::msg::TerrainConsumerStatus>::SharedPtr
    local_consumer_sub_, global_consumer_sub_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_pub_;
  rclcpp::Publisher<sentry_interfaces::msg::SensorHealth>::SharedPtr status_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace sentry_frame_adapter

#endif  // SENTRY_FRAME_ADAPTER__SAFETY_GATE_NODE_HPP_
