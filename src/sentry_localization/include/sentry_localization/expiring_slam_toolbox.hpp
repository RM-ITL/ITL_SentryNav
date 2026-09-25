// Copyright 2026 ITL
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

// A 批（task-2026-09-14-near-cloud-software.md §3 A2）：有最终消费检查的 SLAM 适配入口。
//
// 依据（A0 核对，outputs/near_cloud_impl_20260914/a0_consumer_path.json）：
// sync_slam_toolbox 2.6.10 的实际入图路径为
//   MessageFilter<LaserScan>（TF 等待）→ laserCallback（纯虚）→ q_（独立线程）
//   → run() → addScan 3 参（虚）→ Process/dataset_->Add。
// 裸 LaserScan 无法携带 TTL 穿过 q_，因此本适配器：
// - configure() 时替换基类的裸 LaserScan MessageFilter 为 ExpiringLaserScan 版本
//   （严格路径不订阅裸 LaserScan 话题）；
// - 入队前记录每条扫描的截止时间/地面状态（按 header.stamp 关联；
//   q_ 只由本类回调写入，关联确定性成立）；
// - 在实际采纳点（虚 addScan）用当前 ROS 时钟重查 consume_now < valid_until，
//   超时不得新增位姿图扫描或地图证据（返回 nullptr，不走 Process）。
// 基类未虚化的 run() 通过非虚 2 参 addScan 转发到虚 3 参 addScan（2.6.10 源码核对），
// 本覆盖因此位于全部实际入图路径上；反序列化加载既有位姿图是显式运维动作，
// 不属于本 TTL 契约范围。

#ifndef SENTRY_LOCALIZATION__EXPIRING_SLAM_TOOLBOX_HPP_
#define SENTRY_LOCALIZATION__EXPIRING_SLAM_TOOLBOX_HPP_

#include <cstdint>
#include <deque>
#include <map>
#include <memory>
#include <string>

#include "message_filters/subscriber.h"
#include "rclcpp/rclcpp.hpp"
#include "sentry_interfaces/msg/expiring_laser_scan.hpp"
#include "sentry_interfaces/msg/terrain_consumer_status.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "slam_toolbox/slam_toolbox_sync.hpp"
#include "tf2_ros/message_filter.h"

namespace sentry_localization
{

class ExpiringSlamToolbox : public slam_toolbox::SynchronousSlamToolbox
{
public:
  explicit ExpiringSlamToolbox(rclcpp::NodeOptions options);

  // 基类 configure() 建立裸 LaserScan MessageFilter 后，替换为 ExpiringLaserScan 版本。
  void configure() override;

  // 实际采纳点检查：过期/地面不可用/关联缺失 → 不新增任何位姿图扫描或地图证据。
  karto::LocalizedRangeScan * addScan(
    karto::LaserRangeFinder * laser, const sensor_msgs::msg::LaserScan::ConstSharedPtr & scan,
    karto::Pose2 & karto_pose) override;

  // 供测试与 A3 观测的计数（非线程安全快照，仅诊断用）。
  struct AdmissionCounters
  {
    uint64_t recorded = 0;
    uint64_t rejected_entry_expired = 0;
    uint64_t rejected_entry_ground = 0;
    uint64_t rejected_adoption_expired = 0;
    uint64_t rejected_adoption_ground = 0;
    uint64_t rejected_unknown = 0;
    uint64_t adopted = 0;
    // shadow 模式下“本应拒绝但按 shadow 放行”的计数。
    uint64_t shadow_would_reject = 0;
  };
  AdmissionCounters counters() const;

private:
  struct ScanAdmission
  {
    int64_t source_ns = 0;
    int64_t valid_until_ns = 0;
    bool ground_valid = false;
    uint32_t reset_generation = 0;
    uint64_t clock_epoch = 0;
  };

  void expiringCallback(const sentry_interfaces::msg::ExpiringLaserScan::ConstSharedPtr message);
  bool recordAdmission(
    const sensor_msgs::msg::LaserScan * scan, const ScanAdmission & admission);
  // 返回 true=采纳，false=拒绝；found=false 表示关联缺失（保守拒绝）。
  bool admitAtAdoption(
    const sensor_msgs::msg::LaserScan * scan, const char * & reason, ScanAdmission & admission);
  void reportConsumer(
    const sensor_msgs::msg::LaserScan & scan, const ScanAdmission & admission,
    bool usable, const char * reason);
  // 调用方必须持有 admissions_mutex_。
  void pruneAdmissionsLocked();

  std::unique_ptr<message_filters::Subscriber<sentry_interfaces::msg::ExpiringLaserScan>>
  expiring_sub_;
  std::unique_ptr<tf2_ros::MessageFilter<sentry_interfaces::msg::ExpiringLaserScan>>
  expiring_filter_;

  // q_ keeps an aliasing shared_ptr into each complete ExpiringLaserScan. Pointer
  // identity prevents another message with the same stamp from replacing its TTL.
  std::map<const sensor_msgs::msg::LaserScan *, ScanAdmission> admissions_;
  mutable boost::mutex admissions_mutex_;
  AdmissionCounters counters_;
  mutable boost::mutex counters_mutex_;
  rclcpp::Publisher<sentry_interfaces::msg::TerrainConsumerStatus>::SharedPtr consumer_pub_;
  uint32_t latest_generation_ = 0;
  uint64_t clock_epoch_ = 0;
  int64_t last_input_stamp_ = 0;
  int64_t last_clock_ns_ = 0;

  bool strict_validity_ = false;
  double admission_retention_s_ = 10.0;
  // A3 延迟注入：入队前等待，模拟扫描在内部同步队列的驻留。默认 0（生产无延迟）。
  int test_queue_delay_ms_ = 0;
  rclcpp::Logger logger_{rclcpp::get_logger("ExpiringSlamToolbox")};
};

}  // namespace sentry_localization

#endif  // SENTRY_LOCALIZATION__EXPIRING_SLAM_TOOLBOX_HPP_
