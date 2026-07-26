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

#include <cmath>

#include "pcl/common/transforms.h"
#include "pcl_conversions/pcl_conversions.h"
#include "small_gicp/pcl/pcl_registration.hpp"
#include "small_gicp/util/downsampling_omp.hpp"
#include "tf2_eigen/tf2_eigen.hpp"

namespace small_gicp_relocalization
{

SmallGicpRelocalizationNode::SmallGicpRelocalizationNode(const rclcpp::NodeOptions & options)
: Node("small_gicp_relocalization", options),
  last_registration_time_(0, 0, this->get_clock()->get_clock_type()),
  result_t_(Eigen::Isometry3d::Identity()),
  previous_result_t_(Eigen::Isometry3d::Identity())
{
  this->declare_parameter("num_threads", 4);
  this->declare_parameter("num_neighbors", 20);
  this->declare_parameter("global_leaf_size", 0.25);
  this->declare_parameter("registered_leaf_size", 0.25);
  this->declare_parameter("max_dist_sq", 1.0);
  this->declare_parameter("map_frame", "map");
  this->declare_parameter("odom_frame", "odom");
  this->declare_parameter("base_frame", "");
  this->declare_parameter("robot_base_frame", "");
  this->declare_parameter("lidar_frame", "");
  this->declare_parameter("prior_pcd_file", "");
  this->declare_parameter("init_pose", std::vector<double>{0., 0., 0., 0., 0., 0.});
  this->declare_parameter("input_cloud_topic", "registered_scan");
  // ITL_SentryNav S2.B fork: 默认 true 修复 P0 时间戳红线（继承自 pb2025 审计 2026-03-28）
  this->declare_parameter("tf_publish_with_odom_stamp", true);
  // ITL_SentryNav fork: 重定位质量门控参数（fail-closed）。
  this->declare_parameter("max_correction_translation", 1.0);
  this->declare_parameter("max_correction_rotation", 0.5);
  this->declare_parameter("registration_timeout", 3.0);

  this->get_parameter("num_threads", num_threads_);
  this->get_parameter("num_neighbors", num_neighbors_);
  this->get_parameter("global_leaf_size", global_leaf_size_);
  this->get_parameter("registered_leaf_size", registered_leaf_size_);
  this->get_parameter("max_dist_sq", max_dist_sq_);
  this->get_parameter("map_frame", map_frame_);
  this->get_parameter("odom_frame", odom_frame_);
  this->get_parameter("base_frame", base_frame_);
  this->get_parameter("robot_base_frame", robot_base_frame_);
  this->get_parameter("lidar_frame", lidar_frame_);
  this->get_parameter("prior_pcd_file", prior_pcd_file_);
  this->get_parameter("init_pose", init_pose_);
  this->get_parameter("input_cloud_topic", input_cloud_topic_);
  this->get_parameter("tf_publish_with_odom_stamp", tf_publish_with_odom_stamp_);
  this->get_parameter("max_correction_translation", max_correction_translation_);
  this->get_parameter("max_correction_rotation", max_correction_rotation_);
  this->get_parameter("registration_timeout", registration_timeout_);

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

  tf_buffer_ = std::make_unique<tf2_ros::Buffer>(this->get_clock());
  tf_listener_ = std::make_unique<tf2_ros::TransformListener>(*tf_buffer_);
  tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(this);

  loadGlobalMap(prior_pcd_file_);

  // Downsample points and convert them into pcl::PointCloud<pcl::PointCovariance>
  target_ = small_gicp::voxelgrid_sampling_omp<
    pcl::PointCloud<pcl::PointXYZ>, pcl::PointCloud<pcl::PointCovariance>>(
    *global_map_, global_leaf_size_);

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
    std::chrono::milliseconds(500),  // 2 Hz
    std::bind(&SmallGicpRelocalizationNode::performRegistration, this));

  transform_timer_ = this->create_wall_timer(
    std::chrono::milliseconds(50),  // 20 Hz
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

  // NOTE: Transform global pcd_map (based on `lidar_odom` frame) to the `odom` frame
  //
  // ITL_SentryNav fork: 上游是 `while (true)` 无限死等 TF，构造函数永远不返回，
  // 节点既不 spin 也无法被 SIGINT 干净打断。这里限次重试，超时视为初始化失败，
  // 由 global_map_valid_ 关闭 TF 发布（fail-closed）而不是带着未对齐的地图继续跑。
  Eigen::Affine3d odom_to_lidar_odom;
  bool extrinsic_ready = false;
  for (int attempt = 0; attempt < kInitialTfMaxAttempts && rclcpp::ok(); ++attempt) {
    try {
      auto tf_stamped = tf_buffer_->lookupTransform(
        base_frame_, lidar_frame_, this->now(), rclcpp::Duration::from_seconds(1.0));
      odom_to_lidar_odom = tf2::transformToEigen(tf_stamped.transform);
      RCLCPP_INFO_STREAM(
        this->get_logger(), "odom_to_lidar_odom: translation = "
                              << odom_to_lidar_odom.translation().transpose() << ", rpy = "
                              << odom_to_lidar_odom.rotation().eulerAngles(0, 1, 2).transpose());
      extrinsic_ready = true;
      break;
    } catch (tf2::TransformException & ex) {
      RCLCPP_WARN_THROTTLE(
        this->get_logger(), *this->get_clock(), 1000,
        "Initial TF %s <- %s unavailable yet: %s. Retrying (%d/%d)...",
        base_frame_.c_str(), lidar_frame_.c_str(), ex.what(), attempt + 1,
        kInitialTfMaxAttempts);
      rclcpp::sleep_for(std::chrono::seconds(1));
    }
  }

  if (!extrinsic_ready) {
    RCLCPP_ERROR(
      this->get_logger(),
      "Initial TF %s <- %s never became available after %d attempts; relocalization disabled.",
      base_frame_.c_str(), lidar_frame_.c_str(), kInitialTfMaxAttempts);
    global_map_valid_ = false;
    return;
  }

  pcl::transformPointCloud(*global_map_, *global_map_, odom_to_lidar_odom);
}

void SmallGicpRelocalizationNode::registeredPcdCallback(
  const sensor_msgs::msg::PointCloud2::SharedPtr msg)
{
  last_scan_time_ = msg->header.stamp;
  current_scan_frame_id_ = msg->header.frame_id;

  pcl::PointCloud<pcl::PointXYZ>::Ptr scan(new pcl::PointCloud<pcl::PointXYZ>());
  pcl::fromROSMsg(*msg, *scan);
  *accumulated_cloud_ += *scan;
}

void SmallGicpRelocalizationNode::performRegistration()
{
  if (accumulated_cloud_->empty()) {
    RCLCPP_WARN(this->get_logger(), "No accumulated points to process.");
    return;
  }

  source_ = small_gicp::voxelgrid_sampling_omp<
    pcl::PointCloud<pcl::PointXYZ>, pcl::PointCloud<pcl::PointCovariance>>(
    *accumulated_cloud_, registered_leaf_size_);

  small_gicp::estimate_covariances_omp(*source_, num_neighbors_, num_threads_);

  source_tree_ = std::make_shared<small_gicp::KdTree<pcl::PointCloud<pcl::PointCovariance>>>(
    source_, small_gicp::KdTreeBuilderOMP(num_threads_));

  if (!source_ || !source_tree_) {
    return;
  }

  register_->reduction.num_threads = num_threads_;
  register_->rejector.max_dist_sq = max_dist_sq_;
  register_->optimizer.max_iterations = 10;

  auto result = register_->align(*target_, *source_, *target_tree_, previous_result_t_);

  if (result.converged) {
    // ITL_SentryNav fork: 加位姿跳变门控。GICP 收敛不代表配准正确——错误局部极小值
    // 也会 converged。一次 500ms 周期内 map->odom 不应该跳超过 max_correction_*，
    // 超过则认为是错误吸引子，丢弃本次结果并保留上一帧（fail-closed）。
    const Eigen::Isometry3d delta = previous_result_t_.inverse() * result.T_target_source;
    const double delta_trans = delta.translation().norm();
    const double delta_rot = Eigen::AngleAxisd(delta.rotation()).angle();

    if (delta_trans > max_correction_translation_ || std::abs(delta_rot) > max_correction_rotation_)
    {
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
  if (consecutive_rejections_ < kRejectionEscalationCount) {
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
      "Prior map invalid; refusing to publish %s -> %s.", map_frame_.c_str(),
      odom_frame_.c_str());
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
  if (registration_age > registration_timeout_) {
    RCLCPP_WARN_THROTTLE(
      this->get_logger(), *this->get_clock(), 5000,
      "Last GICP result is %.2f s old (> %.2f s); refusing to publish %s -> %s.",
      registration_age, registration_timeout_, map_frame_.c_str(), odom_frame_.c_str());
    return;
  }

  geometry_msgs::msg::TransformStamped transform_stamped;
  // ITL_SentryNav S2.B fork: 修复 P0 时间戳红线。
  // 当 tf_publish_with_odom_stamp_ 为 true 且 last_scan_time_ 已初始化（非 0），
  // 用最近一次扫描时刻（与 Point-LIO odom 时间基准同源）；否则回退到 this->now()。
  if (tf_publish_with_odom_stamp_ && last_scan_time_.nanoseconds() > 0) {
    transform_stamped.header.stamp = last_scan_time_;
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
  RCLCPP_INFO(
    this->get_logger(), "Received initial pose: [x: %f, y: %f, z: %f]", msg->pose.pose.position.x,
    msg->pose.pose.position.y, msg->pose.pose.position.z);

  Eigen::Isometry3d map_to_robot_base = Eigen::Isometry3d::Identity();
  map_to_robot_base.translation() << msg->pose.pose.position.x, msg->pose.pose.position.y,
    msg->pose.pose.position.z;
  map_to_robot_base.linear() = Eigen::Quaterniond(
                                 msg->pose.pose.orientation.w, msg->pose.pose.orientation.x,
                                 msg->pose.pose.orientation.y, msg->pose.pose.orientation.z)
                                 .toRotationMatrix();

  try {
    auto transform =
      tf_buffer_->lookupTransform(robot_base_frame_, current_scan_frame_id_, tf2::TimePointZero);
    Eigen::Isometry3d robot_base_to_odom = tf2::transformToEigen(transform.transform);
    Eigen::Isometry3d map_to_odom = map_to_robot_base * robot_base_to_odom;

    previous_result_t_ = result_t_ = map_to_odom;
    // ITL_SentryNav fork: 操作员显式给定初值等价于一次有效重定位，刷新门控状态，
    // 否则新初值会被 registration_valid_/新鲜度门控挡住而无法生效。
    last_registration_time_ = this->now();
    registration_valid_ = true;
    // 人工干预视为逃生成功，清零计数器，否则下一次偶发拒绝会立刻触发 ERROR 升级。
    consecutive_rejections_ = 0;
  } catch (tf2::TransformException & ex) {
    RCLCPP_WARN(
      this->get_logger(), "Could not transform initial pose from %s to %s: %s",
      robot_base_frame_.c_str(), current_scan_frame_id_.c_str(), ex.what());
  }
}

}  // namespace small_gicp_relocalization

#include "rclcpp_components/register_node_macro.hpp"
RCLCPP_COMPONENTS_REGISTER_NODE(small_gicp_relocalization::SmallGicpRelocalizationNode)
