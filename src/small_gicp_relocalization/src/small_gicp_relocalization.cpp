// Copyright 2025 Lihan Chen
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

#include "small_gicp_relocalization/small_gicp_relocalization.hpp"

#include <pcl/common/point_tests.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <limits>
#include <stdexcept>

#include "pcl/common/transforms.h"
#include "pcl_conversions/pcl_conversions.h"
#include "small_gicp/pcl/pcl_registration.hpp"
#include "small_gicp/util/downsampling_omp.hpp"
#include "tf2_eigen/tf2_eigen.hpp"

namespace small_gicp_relocalization
{

SmallGicpRelocalizationNode::SmallGicpRelocalizationNode(const rclcpp::NodeOptions & options)
: Node("small_gicp_relocalization", options),
  last_scan_time_(0, 0, this->get_clock()->get_clock_type()),
  last_result_scan_time_(0, 0, this->get_clock()->get_clock_type()),
  last_registration_time_(0, 0, this->get_clock()->get_clock_type()),
  result_t_(Eigen::Isometry3d::Identity()),
  previous_result_t_(Eigen::Isometry3d::Identity())
{
  rcl_interfaces::msg::ParameterDescriptor startup_descriptor;
  startup_descriptor.read_only = true;
  startup_descriptor.description = "Read once at construction; restart relocalization to change it.";
  this->declare_parameter("num_threads", 4, startup_descriptor);
  this->declare_parameter("num_neighbors", 20, startup_descriptor);
  this->declare_parameter("global_leaf_size", 0.25, startup_descriptor);
  this->declare_parameter("registered_leaf_size", 0.25, startup_descriptor);
  this->declare_parameter("max_dist_sq", 1.0, startup_descriptor);
  this->declare_parameter("map_frame", "map", startup_descriptor);
  this->declare_parameter("odom_frame", "odom", startup_descriptor);
  this->declare_parameter("base_frame", "", startup_descriptor);  // Deprecated: prior PCD is already in map.
  this->declare_parameter("registered_cloud_frame_alias", "", startup_descriptor);
  this->declare_parameter("robot_base_frame", "", startup_descriptor);
  this->declare_parameter("lidar_frame", "", startup_descriptor);
  this->declare_parameter("prior_pcd_file", "", startup_descriptor);
  this->declare_parameter("init_pose", std::vector<double>{0., 0., 0., 0., 0., 0.}, startup_descriptor);
  this->declare_parameter("input_cloud_topic", "registered_scan", startup_descriptor);
  // ITL_SentryNav S2.B fork: 默认 true 修复 P0 时间戳红线（继承自 pb2025 审计 2026-03-28）
  this->declare_parameter("tf_publish_with_odom_stamp", true, startup_descriptor);
  // ITL_SentryNav fork: 重定位质量门控参数（fail-closed）。
  this->declare_parameter("max_correction_translation", 1.0, startup_descriptor);
  this->declare_parameter("max_correction_rotation", 0.5, startup_descriptor);
  this->declare_parameter("registration_timeout", 3.0, startup_descriptor);
  const double registration_rate_hz =
    this->declare_parameter<double>("registration_rate_hz", 2.0, startup_descriptor);
  const double transform_publish_rate_hz =
    this->declare_parameter<double>("transform_publish_rate_hz", 20.0, startup_descriptor);
  const int max_iterations = this->declare_parameter<int>("max_iterations", 10, startup_descriptor);
  if (max_iterations < 1) {
    throw std::invalid_argument("max_iterations must be positive");
  }
  const auto timer_period = [](double rate_hz) {
    const double nanoseconds = 1e9 / rate_hz;
    if (!std::isfinite(rate_hz) || rate_hz <= 0.0 || !std::isfinite(nanoseconds) ||
      nanoseconds < 1.0 || nanoseconds >= static_cast<double>(std::numeric_limits<int64_t>::max()))
    {
      throw std::invalid_argument("Relocalization rate must produce a positive int64 nanosecond period");
    }
    return std::chrono::nanoseconds(static_cast<int64_t>(nanoseconds));
  };
  const auto registration_period = timer_period(registration_rate_hz);
  const auto transform_period = timer_period(transform_publish_rate_hz);

  this->get_parameter("num_threads", num_threads_);
  this->get_parameter("num_neighbors", num_neighbors_);
  this->get_parameter("global_leaf_size", global_leaf_size_);
  this->get_parameter("registered_leaf_size", registered_leaf_size_);
  this->get_parameter("max_dist_sq", max_dist_sq_);
  this->get_parameter("map_frame", map_frame_);
  this->get_parameter("odom_frame", odom_frame_);
  this->get_parameter("base_frame", base_frame_);
  this->get_parameter("registered_cloud_frame_alias", registered_cloud_frame_alias_);
  this->get_parameter("robot_base_frame", robot_base_frame_);
  this->get_parameter("lidar_frame", lidar_frame_);
  this->get_parameter("prior_pcd_file", prior_pcd_file_);
  this->get_parameter("init_pose", init_pose_);
  this->get_parameter("input_cloud_topic", input_cloud_topic_);
  this->get_parameter("tf_publish_with_odom_stamp", tf_publish_with_odom_stamp_);
  this->get_parameter("max_correction_translation", max_correction_translation_);
  this->get_parameter("max_correction_rotation", max_correction_rotation_);
  this->get_parameter("registration_timeout", registration_timeout_);
  if (!base_frame_.empty() || !lidar_frame_.empty()) {
    RCLCPP_WARN(
      get_logger(),
      "Legacy base_frame/lidar_frame do not transform the prior: PCD must already use map "
      "coordinates");
  }

  if (
    num_threads_ < 1 || num_neighbors_ < 3 || map_frame_.empty() || odom_frame_.empty() ||
    map_frame_ == odom_frame_ || robot_base_frame_.empty() || init_pose_.size() != 6 ||
    (!registered_cloud_frame_alias_.empty() && registered_cloud_frame_alias_ == map_frame_)) {
    throw std::invalid_argument("Invalid relocalization frames, initialization or neighbor count");
  }
  for (double value :
       {double(global_leaf_size_), double(registered_leaf_size_), double(max_dist_sq_),
        max_correction_translation_, max_correction_rotation_, registration_timeout_}) {
    if (!std::isfinite(value) || value <= 0.)
      throw std::invalid_argument("Relocalization limits must be finite and positive");
  }
  for (double value : init_pose_) {
    if (!std::isfinite(value)) throw std::invalid_argument("Nonfinite initial transform");
  }

  // [x, y, z, roll, pitch, yaw] - init_pose parameters
  if (!init_pose_.empty() && init_pose_.size() >= 6) {
    result_t_.translation() << init_pose_[0], init_pose_[1], init_pose_[2];
    result_t_.linear() =
      Eigen::AngleAxisd(init_pose_[5], Eigen::Vector3d::UnitZ()) *
      Eigen::AngleAxisd(init_pose_[4], Eigen::Vector3d::UnitY()) *
      Eigen::AngleAxisd(init_pose_[3], Eigen::Vector3d::UnitX()).toRotationMatrix();
  }
  previous_result_t_ = result_t_;

  accumulated_cloud_ = std::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
  global_map_ = std::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
  register_ = std::make_shared<
    small_gicp::Registration<small_gicp::GICPFactor, small_gicp::ParallelReductionOMP>>();
  register_->optimizer.max_iterations = max_iterations;

  tf_buffer_ = std::make_unique<tf2_ros::Buffer>(this->get_clock());
  tf_listener_ = std::make_unique<tf2_ros::TransformListener>(*tf_buffer_);
  tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(this);

  loadGlobalMap(prior_pcd_file_);
  if (!global_map_valid_)
    throw std::runtime_error("Prior PCD must contain finite map-frame points");

  // Downsample points and convert them into pcl::PointCloud<pcl::PointCovariance>
  target_ = small_gicp::voxelgrid_sampling_omp<
    pcl::PointCloud<pcl::PointXYZ>, pcl::PointCloud<pcl::PointCovariance>>(
    *global_map_, global_leaf_size_);
  if (target_->size() < static_cast<size_t>(num_neighbors_)) {
    throw std::runtime_error("Prior PCD has too few distinct voxels for covariance estimation");
  }

  // Estimate covariances of points
  small_gicp::estimate_covariances_omp(*target_, num_neighbors_, num_threads_);

  // Create KdTree for target
  target_tree_ = std::make_shared<small_gicp::KdTree<pcl::PointCloud<pcl::PointCovariance>>>(
    target_, small_gicp::KdTreeBuilderOMP(num_threads_));

  pcd_sub_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
    input_cloud_topic_, 10,
    std::bind(&SmallGicpRelocalizationNode::registeredPcdCallback, this, std::placeholders::_1));

  initial_pose_sub_ = this->create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
    "initialpose", 10,
    std::bind(&SmallGicpRelocalizationNode::initialPoseCallback, this, std::placeholders::_1));

  register_timer_ = this->create_wall_timer(
    registration_period,
    std::bind(&SmallGicpRelocalizationNode::performRegistration, this));

  transform_timer_ = this->create_wall_timer(
    transform_period,
    std::bind(&SmallGicpRelocalizationNode::publishTransform, this));
}

void SmallGicpRelocalizationNode::loadGlobalMap(const std::string & file_name)
{
  // ITL_SentryNav fork: 缺图/空图必须 fail-closed。上游在这里只打 ERROR 然后 return，
  // 随后 publishTransform 仍会以 result_t_ 的初值（单位阵）广播 map->odom，
  // 等于在没有先验地图的情况下宣称"重定位成功"，是 fail-open 安全缺口。
  if (pcl::io::loadPCDFile<pcl::PointXYZ>(file_name, *global_map_) == -1) {
    RCLCPP_ERROR(this->get_logger(), "Couldn't read PCD file: %s", file_name.c_str());
    global_map_valid_ = false;
    return;
  }
  if (global_map_->points.empty()) {
    RCLCPP_ERROR(this->get_logger(), "Prior PCD map is empty: %s", file_name.c_str());
    global_map_valid_ = false;
    return;
  }
  global_map_valid_ = true;
  RCLCPP_INFO(this->get_logger(), "Loaded global map with %zu points", global_map_->points.size());

  // PCD coordinates are map coordinates, exported from the mapping session. A live
  // odom<-lidar transform describes the current sensor pose and must never move this prior.
  global_map_->erase(
    std::remove_if(
      global_map_->begin(), global_map_->end(),
      [](const pcl::PointXYZ & p) { return !pcl::isFinite(p); }),
    global_map_->end());
  global_map_valid_ = global_map_->size() >= static_cast<size_t>(num_neighbors_);
}

void SmallGicpRelocalizationNode::registeredPcdCallback(
  const sensor_msgs::msg::PointCloud2::SharedPtr msg)
{
  if (msg->header.stamp.sec < 0 || msg->header.stamp.nanosec >= 1000000000U) {
    registration_valid_ = false;
    accumulated_cloud_->clear();
    return;
  }
  const rclcpp::Time stamp(msg->header.stamp, get_clock()->get_clock_type());
  const double age = (now() - stamp).seconds();
  if (
    (msg->header.frame_id != odom_frame_ &&
     (registered_cloud_frame_alias_.empty() ||
      msg->header.frame_id != registered_cloud_frame_alias_)) ||
    stamp.nanoseconds() <= 0 || age < -0.05 || age > registration_timeout_ ||
    (last_scan_time_.nanoseconds() > 0 && stamp <= last_scan_time_)) {
    registration_valid_ = false;
    accumulated_cloud_->clear();
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 2000,
      "Rejecting registered cloud: unexpected frame, stale/future or non-increasing measurement "
      "stamp");
    return;
  }
  pcl::PointCloud<pcl::PointXYZ> scan;
  pcl::fromROSMsg(*msg, scan);
  scan.erase(
    std::remove_if(
      scan.begin(), scan.end(), [](const pcl::PointXYZ & p) { return !pcl::isFinite(p); }),
    scan.end());
  if (
    scan.size() < static_cast<size_t>(num_neighbors_) ||
    accumulated_cloud_->size() + scan.size() > 1000000) {
    registration_valid_ = false;
    accumulated_cloud_->clear();
    return;
  }
  last_scan_time_ = stamp;
  current_scan_frame_id_ = odom_frame_;  // Explicit alias has identical numeric coordinates.
  *accumulated_cloud_ += scan;
}

void SmallGicpRelocalizationNode::performRegistration()
{
  if (!global_map_valid_ || accumulated_cloud_->empty()) {
    RCLCPP_WARN(this->get_logger(), "No accumulated points to process.");
    return;
  }

  source_ = small_gicp::voxelgrid_sampling_omp<
    pcl::PointCloud<pcl::PointXYZ>, pcl::PointCloud<pcl::PointCovariance>>(
    *accumulated_cloud_, registered_leaf_size_);
  if (source_->size() < static_cast<size_t>(num_neighbors_)) {
    accumulated_cloud_->clear();
    registration_valid_ = false;
    return;
  }

  small_gicp::estimate_covariances_omp(*source_, num_neighbors_, num_threads_);

  source_tree_ = std::make_shared<small_gicp::KdTree<pcl::PointCloud<pcl::PointCovariance>>>(
    source_, small_gicp::KdTreeBuilderOMP(num_threads_));

  if (!source_ || !source_tree_ || source_->size() < static_cast<size_t>(num_neighbors_)) {
    accumulated_cloud_->clear();
    registration_valid_ = false;
    return;
  }

  register_->reduction.num_threads = num_threads_;
  register_->rejector.max_dist_sq = max_dist_sq_;

  auto result = register_->align(*target_, *source_, *target_tree_, previous_result_t_);

  if (
    result.converged && result.T_target_source.matrix().allFinite() &&
    result.num_inliers >= static_cast<size_t>(num_neighbors_)) {
    // ITL_SentryNav fork: 加位姿跳变门控。GICP 收敛不代表配准正确——错误局部极小值
    // 也会 converged。一次配准周期内 map->odom 不应该跳超过 max_correction_*，
    // 超过则认为是错误吸引子，丢弃本次结果并保留上一帧（fail-closed）。
    const Eigen::Isometry3d delta = previous_result_t_.inverse() * result.T_target_source;
    const double delta_trans = delta.translation().norm();
    const double delta_rot = Eigen::AngleAxisd(delta.rotation()).angle();

    if (
      delta_trans > max_correction_translation_ || std::abs(delta_rot) > max_correction_rotation_) {
      RCLCPP_WARN(
        this->get_logger(),
        "GICP converged but correction jumped (trans=%.3f m > %.3f, rot=%.3f rad > %.3f); "
        "rejecting this result.",
        delta_trans, max_correction_translation_, std::abs(delta_rot), max_correction_rotation_);
      registration_valid_ = false;
      noteRejection("correction jump");
    } else {
      result_t_ = previous_result_t_ = result.T_target_source;
      last_registration_time_ = this->now();
      last_result_scan_time_ = last_scan_time_;
      registration_valid_ = true;
      consecutive_rejections_ = 0;
    }
  } else {
    RCLCPP_WARN(this->get_logger(), "GICP did not converge.");
    registration_valid_ = false;
    noteRejection("no convergence");
  }

  accumulated_cloud_->clear();
}

void SmallGicpRelocalizationNode::noteRejection(const char * reason)
{
  // ITL_SentryNav fork: 门控是 fail-closed 且**无自动逃生路径**——真实修正量确实
  // 超过 max_correction_translation 时（例如车被搬动、或先验地图与现场偏差过大），
  // 每一帧都会被拒，registration_valid_ 永远回不到 true，map->odom 就此停发，
  // Nav2 的整条全局链（map 系目标、global costmap、静态层）随之失效。
  // 唯一出路是操作员发 /initialpose 重置初值。既然设计上不打算放宽门控，
  // 至少要让这个状态在日志里明确到"该人工干预了"，而不是持续刷 WARN 让人以为在自愈。
  ++consecutive_rejections_;
  if (consecutive_rejections_ < REJECTION_ESCALATION_COUNT) {
    return;
  }
  RCLCPP_ERROR_THROTTLE(
    this->get_logger(), *this->get_clock(), 2000,
    "Relocalization has been rejected %d consecutive times (latest reason: %s). "
    "map->odom is NOT being published and there is no automatic recovery from this state: "
    "Nav2's global chain is down. Publish /initialpose to reset the registration seed.",
    consecutive_rejections_, reason);
}

void SmallGicpRelocalizationNode::publishTransform()
{
  if (result_t_.matrix().isZero()) {
    return;
  }

  // ITL_SentryNav fork: fail-closed 门控。上游只挡 isZero()，而 result_t_ 初值是
  // 单位阵，所以缺 PCD / GICP 不收敛 / 结果早已过期时仍会持续广播恒等 map->odom，
  // 让下游误以为重定位有效。这里要求：先验地图有效 + 至少成功配准过一次 + 结果新鲜。
  if (!global_map_valid_) {
    RCLCPP_ERROR_THROTTLE(
      this->get_logger(), *this->get_clock(), 5000,
      "Prior map invalid; refusing to publish %s -> %s.", map_frame_.c_str(), odom_frame_.c_str());
    return;
  }

  if (!registration_valid_ || last_registration_time_.nanoseconds() == 0) {
    RCLCPP_WARN_THROTTLE(
      this->get_logger(), *this->get_clock(), 5000,
      "No valid GICP registration yet; refusing to publish %s -> %s.", map_frame_.c_str(),
      odom_frame_.c_str());
    return;
  }

  const double registration_age = (this->now() - last_registration_time_).seconds();
  const double scan_age = (this->now() - last_result_scan_time_).seconds();
  if (
    registration_age > registration_timeout_ || registration_age < 0. ||
    scan_age > registration_timeout_ || scan_age < -0.05) {
    RCLCPP_WARN_THROTTLE(
      this->get_logger(), *this->get_clock(), 5000,
      "Last GICP result is %.2f s old (> %.2f s); refusing to publish %s -> %s.", registration_age,
      registration_timeout_, map_frame_.c_str(), odom_frame_.c_str());
    return;
  }

  geometry_msgs::msg::TransformStamped transform_stamped;
  // ITL_SentryNav S2.B fork: 修复 P0 时间戳红线。
  // 当 tf_publish_with_odom_stamp_ 为 true 且 last_result_scan_time_ 已初始化（非 0），
  // 用最近一次成功配准的扫描时刻（与 Point-LIO odom 时间基准同源）；否则回退到 this->now()。
  if (tf_publish_with_odom_stamp_ && last_result_scan_time_.nanoseconds() > 0) {
    transform_stamped.header.stamp = last_result_scan_time_;
  } else {
    transform_stamped.header.stamp = this->now();
  }
  transform_stamped.header.frame_id = map_frame_;
  transform_stamped.child_frame_id = odom_frame_;

  const Eigen::Vector3d translation = result_t_.translation();
  const Eigen::Quaterniond rotation(result_t_.rotation());

  transform_stamped.transform.translation.x = translation.x();
  transform_stamped.transform.translation.y = translation.y();
  transform_stamped.transform.translation.z = translation.z();
  transform_stamped.transform.rotation.x = rotation.x();
  transform_stamped.transform.rotation.y = rotation.y();
  transform_stamped.transform.rotation.z = rotation.z();
  transform_stamped.transform.rotation.w = rotation.w();

  tf_broadcaster_->sendTransform(transform_stamped);
}

void SmallGicpRelocalizationNode::initialPoseCallback(
  const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr msg)
{
  const auto & pose = msg->pose.pose;
  Eigen::Quaterniond q(
    pose.orientation.w, pose.orientation.x, pose.orientation.y, pose.orientation.z);
  Eigen::Vector3d position(pose.position.x, pose.position.y, pose.position.z);
  if (
    msg->header.frame_id != map_frame_ || !position.allFinite() || !q.coeffs().allFinite() ||
    !std::isfinite(q.norm()) || q.norm() < 1e-6) {
    RCLCPP_WARN(
      get_logger(), "Initial pose must be a finite, nonzero-quaternion pose in map_frame");
    return;
  }
  Eigen::Isometry3d map_to_robot_base = Eigen::Isometry3d::Identity();
  map_to_robot_base.translation() = position;
  map_to_robot_base.linear() = q.normalized().toRotationMatrix();
  try {
    // T_map_odom = T_map_base * T_base_odom. The incoming cloud may use camera_init
    // as an explicit numeric alias; that alias is not a TF-tree frame.
    const auto transform =
      tf_buffer_->lookupTransform(robot_base_frame_, odom_frame_, tf2::TimePointZero);
    const rclcpp::Time stamp(transform.header.stamp, get_clock()->get_clock_type());
    if (
      stamp.nanoseconds() != 0 &&
      ((now() - stamp).seconds() > registration_timeout_ || (now() - stamp).seconds() < -0.05)) {
      RCLCPP_WARN(get_logger(), "Initial pose rejected: odom-to-base TF is stale");
      return;
    }
    previous_result_t_ =
      map_to_robot_base * Eigen::Isometry3d(tf2::transformToEigen(transform.transform));
    accumulated_cloud_->clear();
    registration_valid_ = false;  // A user seed is not a successful scan registration.
    consecutive_rejections_ = 0;
    RCLCPP_INFO(
      get_logger(), "Initial registration seed updated; awaiting measured cloud confirmation");
  } catch (tf2::TransformException & ex) {
    RCLCPP_WARN(
      get_logger(), "Initial pose requires %s <- %s TF: %s", robot_base_frame_.c_str(),
      odom_frame_.c_str(), ex.what());
  }
}

}  // namespace small_gicp_relocalization

#include "rclcpp_components/register_node_macro.hpp"
RCLCPP_COMPONENTS_REGISTER_NODE(small_gicp_relocalization::SmallGicpRelocalizationNode)
