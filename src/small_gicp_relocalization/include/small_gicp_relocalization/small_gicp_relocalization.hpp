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

#ifndef SMALL_GICP_RELOCALIZATION__SMALL_GICP_RELOCALIZATION_HPP_
#define SMALL_GICP_RELOCALIZATION__SMALL_GICP_RELOCALIZATION_HPP_

#include <memory>
#include <string>
#include <vector>

#include "geometry_msgs/msg/pose_with_covariance_stamped.hpp"
#include "pcl/io/pcd_io.h"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "small_gicp/ann/kdtree_omp.hpp"
#include "small_gicp/factors/gicp_factor.hpp"
#include "small_gicp/pcl/pcl_point.hpp"
#include "small_gicp/registration/reduction_omp.hpp"
#include "small_gicp/registration/registration.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_broadcaster.h"
#include "tf2_ros/transform_listener.h"

namespace small_gicp_relocalization
{

class SmallGicpRelocalizationNode : public rclcpp::Node
{
public:
  explicit SmallGicpRelocalizationNode(const rclcpp::NodeOptions & options);

private:
  void registeredPcdCallback(const sensor_msgs::msg::PointCloud2::SharedPtr msg);
  void loadGlobalMap(const std::string & file_name);
  void performRegistration();
  /// 记录一次配准被拒；连续拒绝达阈值后升级为 ERROR，提示门控无自动逃生、需 /initialpose。
  void noteRejection(const char * reason);
  void publishTransform();
  void initialPoseCallback(const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr msg);

  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr pcd_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr initial_pose_sub_;

  int num_threads_;
  int num_neighbors_;
  float global_leaf_size_;
  float registered_leaf_size_;
  float max_dist_sq_;
  std::vector<double> init_pose_;

  std::string map_frame_;
  std::string odom_frame_;
  std::string prior_pcd_file_;
  std::string base_frame_;
  std::string robot_base_frame_;
  std::string lidar_frame_;
  std::string current_scan_frame_id_;
  std::string input_cloud_topic_;
  rclcpp::Time last_scan_time_;
  // ITL_SentryNav S2.B fork: 当 true，publishTransform 用 last_scan_time_ 给 map→odom TF 打戳，
  // 与 Point-LIO odom 时间基准对齐，修复 P0 时间戳红线（继承自 pb2025 审计 2026-03-28）。
  // 当 false，沿用上游 this->now() 行为。
  bool tf_publish_with_odom_stamp_;

  // ITL_SentryNav fork: 重定位 fail-closed 门控。上游无任何质量判据，缺 PCD /
  // GICP 不收敛 / 结果过期时仍会广播恒等 map->odom（fail-open 安全缺口）。
  /// 初始重定位 TF 的最大重试次数；超时视为初始化失败而不是无限死等。
  /// 单次约 2 s（lookupTransform 1 s 超时 + 失败后 sleep 1 s），故上限约 60 s。
  static constexpr int INITIAL_TF_MAX_ATTEMPTS = 30;
  /// 先验地图是否成功加载且非空；false 时禁止发布 map->odom。
  bool global_map_valid_{false};
  /// 是否已有一次通过跳变门控的成功配准；false 时禁止发布 map->odom。
  bool registration_valid_{false};
  /// 最近一次有效配准（或操作员 initialpose）的时刻，用于新鲜度门控。
  rclcpp::Time last_registration_time_;
  /// 单次配准允许的最大平移/旋转修正量，超过视为错误吸引子并丢弃。
  double max_correction_translation_{1.0};
  double max_correction_rotation_{0.5};
  /// 配准结果最大有效期（秒），超过则停止发布。
  double registration_timeout_{3.0};
  /// 连续被拒次数；门控无自动逃生路径，累计到阈值后把日志升级为 ERROR 提示人工干预。
  int consecutive_rejections_{0};
  /// 连续拒绝多少次后升级日志等级。500ms 周期 × 6 ≈ 3 s，与 registration_timeout_ 同量级。
  static constexpr int REJECTION_ESCALATION_COUNT = 6;

  Eigen::Isometry3d result_t_;
  Eigen::Isometry3d previous_result_t_;

  pcl::PointCloud<pcl::PointXYZ>::Ptr global_map_;
  pcl::PointCloud<pcl::PointXYZ>::Ptr registered_scan_;
  pcl::PointCloud<pcl::PointXYZ>::Ptr accumulated_cloud_;
  pcl::PointCloud<pcl::PointCovariance>::Ptr target_;
  pcl::PointCloud<pcl::PointCovariance>::Ptr source_;

  std::shared_ptr<small_gicp::KdTree<pcl::PointCloud<pcl::PointCovariance>>> target_tree_;
  std::shared_ptr<small_gicp::KdTree<pcl::PointCloud<pcl::PointCovariance>>> source_tree_;
  std::shared_ptr<
    small_gicp::Registration<small_gicp::GICPFactor, small_gicp::ParallelReductionOMP>>
    register_;

  rclcpp::TimerBase::SharedPtr transform_timer_;
  rclcpp::TimerBase::SharedPtr register_timer_;

  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::unique_ptr<tf2_ros::TransformListener> tf_listener_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
};

}  // namespace small_gicp_relocalization

#endif  // SMALL_GICP_RELOCALIZATION__SMALL_GICP_RELOCALIZATION_HPP_
