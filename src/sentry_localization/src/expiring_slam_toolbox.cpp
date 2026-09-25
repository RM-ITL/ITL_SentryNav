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

#include "sentry_localization/expiring_slam_toolbox.hpp"

#include <chrono>
#include <thread>

namespace sentry_localization
{

using sentry_interfaces::msg::ExpiringLaserScan;
using karto::LaserRangeFinder;
using karto::LocalizedRangeScan;
using karto::Pose2;
using toolbox_types::PosedScan;

ExpiringSlamToolbox::ExpiringSlamToolbox(rclcpp::NodeOptions options)
: SynchronousSlamToolbox(options)
{
  strict_validity_ = declare_parameter<bool>("strict_validity", false);
  admission_retention_s_ = declare_parameter<double>("admission_retention_s", 10.0);
  test_queue_delay_ms_ = declare_parameter<int>("test_queue_delay_ms", 0);
  if (!std::isfinite(admission_retention_s_) || admission_retention_s_ <= 0.0) {
    throw std::invalid_argument("admission_retention_s 必须是有限正数");
  }
  if (test_queue_delay_ms_ < 0) {
    throw std::invalid_argument("test_queue_delay_ms 必须 >= 0（A3 延迟注入，默认 0）");
  }
  logger_ = get_logger();
  consumer_pub_ = create_publisher<sentry_interfaces::msg::TerrainConsumerStatus>(
    "consumer_status", 10);
}

void ExpiringSlamToolbox::configure()
{
  // 基类完成全部初始化（TF、pose_helper、smapper、solver、线程与裸 LaserScan 过滤器）。
  SynchronousSlamToolbox::configure();

  // 替换裸 LaserScan 订阅：严格路径不订阅旧 LaserScan 话题（计划 §3 A2）。
  // configure() 尚未 spin，旧过滤器不会交付任何回调，销毁安全。
  scan_filter_.reset();
  scan_filter_sub_.reset();

  const std::string expiring_topic = "expiring_scan";
  expiring_sub_ = std::make_unique<message_filters::Subscriber<ExpiringLaserScan>>(
    shared_from_this().get(), expiring_topic, rmw_qos_profile_sensor_data);
  expiring_filter_ = std::make_unique<tf2_ros::MessageFilter<ExpiringLaserScan>>(
    *expiring_sub_, *tf_, odom_frame_, scan_queue_size_, shared_from_this(),
    tf2::durationFromSec(transform_timeout_.seconds()));
  expiring_filter_->registerCallback(
    std::bind(
      &ExpiringSlamToolbox::expiringCallback, this, std::placeholders::_1));

  RCLCPP_INFO(
    logger_,
    "ExpiringSlamToolbox 就绪：订阅 ExpiringLaserScan（%s，目标 TF 系 %s），"
    "strict_validity=%s，最终采纳检查位于虚 addScan",
    expiring_topic.c_str(), odom_frame_.c_str(), strict_validity_ ? "true" : "false");
}

void ExpiringSlamToolbox::expiringCallback(const ExpiringLaserScan::ConstSharedPtr message)
{
  // 与基类 laserCallback 相同的入队前置（TF 已由 MessageFilter 等待）。
  const sensor_msgs::msg::LaserScan::ConstSharedPtr scan(
    message, &message->scan);
  const auto ns = [](const builtin_interfaces::msg::Time & t) -> int64_t {
      if (t.sec < 0 || t.nanosec >= 1000000000U) {return 0;}
      return static_cast<int64_t>(t.sec) * 1000000000LL + t.nanosec;
    };
  ScanAdmission admission;
  admission.source_ns = ns(scan->header.stamp);
  admission.valid_until_ns = ns(message->valid_until);
  admission.ground_valid = message->ground_valid;
  admission.reset_generation = message->reset_generation;
  const int64_t entry_now_ns = now().nanoseconds();
  if (message->source != "mapping_projection" || message->header != scan->header ||
    admission.source_ns <= 0 || admission.source_ns > entry_now_ns) {
    reportConsumer(*scan, admission, false, "invalid_identity");
    return;
  }
  {
    boost::mutex::scoped_lock lock(admissions_mutex_);
    if (entry_now_ns < last_clock_ns_) {
      admissions_.clear();
      ++clock_epoch_;
      last_input_stamp_ = 0;
    }
    last_clock_ns_ = entry_now_ns;
    if (message->reset_generation < latest_generation_) {
      reportConsumer(*scan, admission, false, "old_generation");
      return;
    }
    if (message->reset_generation > latest_generation_) {
      admissions_.clear();
      latest_generation_ = message->reset_generation;
      last_input_stamp_ = 0;
    }
    if (admission.source_ns <= last_input_stamp_) {
      reportConsumer(*scan, admission, false, "repeated_or_old_stamp");
      return;
    }
    last_input_stamp_ = admission.source_ns;
    admission.clock_epoch = clock_epoch_;
  }
  if (strict_validity_ && (!admission.ground_valid || entry_now_ns >= admission.valid_until_ns)) {
    boost::mutex::scoped_lock lock(counters_mutex_);
    if (!admission.ground_valid) {++counters_.rejected_entry_ground;}
    else {++counters_.rejected_entry_expired;}
    reportConsumer(*scan, admission, false,
      admission.ground_valid ? "expired_at_entry" : "ground_invalid");
    return;
  }
  scan_header = scan->header;

  Pose2 pose;
  if (!pose_helper_->getOdomPose(pose, scan->header.stamp)) {
    // pose_helper_ 吞掉异常类型；这里补一次同样查询以暴露原因（诊断需要）。
    geometry_msgs::msg::TransformStamped base_ident;
    base_ident.header.stamp = scan->header.stamp;
    base_ident.header.frame_id = base_frame_;
    base_ident.transform.rotation.w = 1.0;
    std::string reason;
    try {
      tf_->transform(base_ident, odom_frame_);
    } catch (const tf2::TransformException & error) {
      reason = error.what();
    }
    RCLCPP_WARN_THROTTLE(
      logger_, *get_clock(), 1000,
      "ExpiringSlamToolbox: 无法计算 odom 位姿（%s），丢弃扫描", reason.c_str());
    return;
  }

  LaserRangeFinder * laser = getLaser(scan);
  if (!laser) {
    RCLCPP_WARN_THROTTLE(
      logger_, *get_clock(), 1000, "ExpiringSlamToolbox: 无法为 %s 创建激光器，丢弃扫描",
      scan->header.frame_id.c_str());
    return;
  }

  if (!shouldProcessScan(scan, pose)) {
    return;
  }

  // Metadata and q_ retain the identity of the same owning message.
  if (!recordAdmission(scan.get(), admission)) {
    reportConsumer(*scan, admission, false, "admission_queue_full");
    return;
  }
  {
    boost::mutex::scoped_lock lock(q_mutex_);
    q_.push(PosedScan(scan, pose));
  }
}

karto::LocalizedRangeScan * ExpiringSlamToolbox::addScan(
  karto::LaserRangeFinder * laser, const sensor_msgs::msg::LaserScan::ConstSharedPtr & scan,
  karto::Pose2 & karto_pose)
{
  // The injected delay is inside the consumer thread, after q_ has handed off
  // the complete scan and before any Process/dataset insertion.
  if (test_queue_delay_ms_ > 0) {
    std::this_thread::sleep_for(std::chrono::milliseconds(test_queue_delay_ms_));
  }
  const char * reason = "ok";
  ScanAdmission admission;
  if (!admitAtAdoption(scan.get(), reason, admission)) {
    reportConsumer(*scan, admission, false, reason);
    if (strict_validity_) {
      RCLCPP_WARN_THROTTLE(logger_, *get_clock(), 1000,
        "ExpiringSlamToolbox: 采纳点拒绝扫描（%s），不新增地图证据", reason);
      return nullptr;
    }
    boost::mutex::scoped_lock lock(counters_mutex_);
    counters_.shadow_would_reject++;
  }
  auto * result = SlamToolbox::addScan(laser, scan, karto_pose);
  if (result != nullptr) {
    boost::mutex::scoped_lock lock(counters_mutex_);
    counters_.adopted++;
  }
  reportConsumer(*scan, admission, true, result ? "adopted" : "valid_not_inserted");
  return result;
}

ExpiringSlamToolbox::AdmissionCounters ExpiringSlamToolbox::counters() const
{
  boost::mutex::scoped_lock lock(counters_mutex_);
  return counters_;
}

bool ExpiringSlamToolbox::recordAdmission(
  const sensor_msgs::msg::LaserScan * scan, const ScanAdmission & admission)
{
  boost::mutex::scoped_lock lock(admissions_mutex_);
  pruneAdmissionsLocked();
  if (admissions_.size() >= 256u) {return false;}
  admissions_.emplace(scan, admission);
  boost::mutex::scoped_lock counter_lock(counters_mutex_);
  counters_.recorded++;
  return true;
}

bool ExpiringSlamToolbox::admitAtAdoption(
  const sensor_msgs::msg::LaserScan * scan, const char * & reason, ScanAdmission & admission)
{
  const int64_t now_ns = now().nanoseconds();
  {
    boost::mutex::scoped_lock lock(admissions_mutex_);
    const auto it = admissions_.find(scan);
    if (it == admissions_.end()) {
      reason = "admission_record_missing";
      boost::mutex::scoped_lock counter_lock(counters_mutex_);
      counters_.rejected_unknown++;
      return false;
    }
    admission = it->second;
    admissions_.erase(it);
    if (admission.clock_epoch != clock_epoch_ ||
      admission.reset_generation != latest_generation_ || now_ns < admission.source_ns) {
      reason = "clock_or_generation_changed";
      return false;
    }
  }
  if (!admission.ground_valid) {
    reason = "ground_invalid";
    boost::mutex::scoped_lock lock(counters_mutex_);
    counters_.rejected_adoption_ground++;
    return false;
  }
  if (now_ns >= admission.valid_until_ns) {
    reason = "expired_at_adoption";
    boost::mutex::scoped_lock lock(counters_mutex_);
    counters_.rejected_adoption_expired++;
    return false;
  }
  return true;
}

void ExpiringSlamToolbox::pruneAdmissionsLocked()
{
  const int64_t cutoff_ns = now().nanoseconds() -
    static_cast<int64_t>(admission_retention_s_ * 1e9);
  for (auto it = admissions_.begin(); it != admissions_.end();) {
    if (it->second.source_ns < cutoff_ns) {it = admissions_.erase(it);}
    else {++it;}
  }
}

void ExpiringSlamToolbox::reportConsumer(
  const sensor_msgs::msg::LaserScan & scan, const ScanAdmission & admission,
  bool usable, const char * reason)
{
  sentry_interfaces::msg::TerrainConsumerStatus status;
  status.header = scan.header;
  status.consumer = "slam_toolbox";
  status.reset_generation = admission.reset_generation;
  status.consumed_at = now();
  status.valid_until = rclcpp::Time(admission.valid_until_ns);
  status.usable = usable;
  status.accepted_points = usable ? scan.ranges.size() : 0u;
  status.rejected_points = usable ? 0u : scan.ranges.size();
  status.diagnostic = reason;
  consumer_pub_->publish(status);
}

}  // namespace sentry_localization
