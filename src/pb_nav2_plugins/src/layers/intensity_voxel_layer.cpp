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

#include "pb_nav2_plugins/layers/intensity_voxel_layer.hpp"

#include <exception>
#include <memory>
#include <vector>

#include "pb_nav2_plugins/layers/point_expiry.hpp"
#include "sentry_interfaces/terrain_coverage.hpp"
#include "sensor_msgs/point_cloud2_iterator.hpp"

#define VOXEL_BITS 16

using nav2_costmap_2d::FREE_SPACE;
using nav2_costmap_2d::LETHAL_OBSTACLE;
using nav2_costmap_2d::NO_INFORMATION;

using nav2_costmap_2d::Observation;
using nav2_costmap_2d::ObservationBuffer;

namespace
{
int64_t stampNs(const builtin_interfaces::msg::Time & stamp)
{
  if (stamp.sec < 0 || stamp.nanosec >= 1000000000U) {
    return 0;
  }
  return static_cast<int64_t>(stamp.sec) * 1000000000LL + stamp.nanosec;
}

bool usableTerrain(const sentry_interfaces::msg::TerrainCloudStatus & status, bool allow_partial = false)
{
  return sentry_interfaces::terrainCoverageUsable(status, allow_partial);
}
// 推进可选的到期字段迭代器（未启用时为空，保持与 x/y/z/i 的同步步进）。
template <typename IteratorPtr>
inline void increment_optional(const IteratorPtr & it)
{
  if (it) {
    ++(*it);
  }
}
}  // namespace

namespace pb_nav2_costmap_2d
{

void IntensityVoxelLayer::onInitialize()
{
  auto node = node_.lock();
  clock_ = node->get_clock();
  ObstacleLayer::onInitialize();
  footprint_clearing_enabled_ =
    node->get_parameter(name_ + ".footprint_clearing_enabled").as_bool();
  enabled_ = node->get_parameter(name_ + ".enabled").as_bool();
  max_obstacle_height_ = node->get_parameter(name_ + ".max_obstacle_height").as_double();
  combination_method_ = node->get_parameter(name_ + ".combination_method").as_int();

  auto declare_if_not = [&](const std::string & param, auto default_val) {
    if (!node->has_parameter(param)) {
      node->declare_parameter(param, default_val);
    }
    return node->get_parameter(param);
  };

  size_z_ = declare_if_not(name_ + ".z_voxels", 16).as_int();
  origin_z_ = declare_if_not(name_ + ".origin_z", 16.0).as_double();
  min_obstacle_intensity_ = declare_if_not(name_ + ".min_obstacle_intensity", 0.1).as_double();
  max_obstacle_intensity_ = declare_if_not(name_ + ".max_obstacle_intensity", 2.0).as_double();
  z_resolution_ = declare_if_not(name_ + ".z_resolution", 0.05).as_double();
  unknown_threshold_ =
    declare_if_not(name_ + ".unknown_threshold", 15).as_int() + (VOXEL_BITS - size_z_);
  mark_threshold_ = declare_if_not(name_ + ".mark_threshold", 0).as_int();
  publish_voxel_ = declare_if_not(name_ + ".publish_voxel_map", false).as_bool();
  // A 批（task-2026-09-14-near-cloud-software.md §3 A2）：消费时逐点有效期。
  // true 时观察云必须携带 t_sec/t_nsec；过期点不标障，全部到期/字段缺失的源
  // 判非 current。默认 false（shadow），验收后随 A 一起启用。
  require_point_expiry_ = declare_if_not(name_ + ".require_point_expiry", false).as_bool();
  allow_partial_terrain_ = declare_if_not(name_ + ".allow_partial_terrain", false).as_bool();
  if (allow_partial_terrain_ && (!require_point_expiry_ || footprint_clearing_enabled_ ||
    combination_method_ != 1 || layered_costmap_->getGlobalFrameID() != "odom")) {
    throw std::invalid_argument("partial terrain requires expiry, odom, max combination and no footprint clearing");
  }
  if (require_point_expiry_) {
    terrain_source_ =
      declare_if_not(name_ + ".terrain_source", std::string("terrain_analysis")).as_string();
    consumer_name_ =
      declare_if_not(name_ + ".consumer_name", std::string("local_costmap")).as_string();
    const auto status_topic = declare_if_not(
      name_ + ".terrain_status_topic", std::string("/terrain_map_status")).as_string();
    const auto consumer_topic = declare_if_not(
      name_ + ".consumer_status_topic", std::string("terrain_consumer_status")).as_string();
    terrain_timeout_s_ = declare_if_not(name_ + ".terrain_timeout_s", 0.3).as_double();
    if (!std::isfinite(terrain_timeout_s_) || terrain_timeout_s_ <= 0.0 ||
      marking_buffers_.size() != 1) {
      throw std::invalid_argument("strict terrain requires one observation source and a timeout");
    }
    status_sub_ = node->create_subscription<sentry_interfaces::msg::TerrainCloudStatus>(
      status_topic, 10, [this](sentry_interfaces::msg::TerrainCloudStatus::ConstSharedPtr msg) {
        const int64_t stamp = stampNs(msg->header.stamp);
        if (msg->source != terrain_source_ || msg->header.frame_id != "odom" || stamp <= 0) {
          return;
        }
        std::lock_guard<std::mutex> lock(statuses_mutex_);
        if (!statuses_.empty()) {
          const auto & latest = statuses_.rbegin()->second;
          if (msg->reset_generation < latest.reset_generation) {
            return;
          }
          if (msg->reset_generation > latest.reset_generation) {
            statuses_.clear();
          } else if (stamp == statuses_.rbegin()->first && usableTerrain(*msg, allow_partial_terrain_)) {
            return;
          }
        }
        statuses_[stamp] = *msg;
        while (statuses_.size() > 64) {
          statuses_.erase(statuses_.begin());
        }
      });
    consumer_pub_ = node->create_publisher<sentry_interfaces::msg::TerrainConsumerStatus>(
      consumer_topic, 10);
  }

  if (publish_voxel_) {
    voxel_pub_ = node->create_publisher<nav2_msgs::msg::VoxelGrid>("voxel_grid", 1);
  }

  matchSize();
  logger_ = node->get_logger();
}

IntensityVoxelLayer::~IntensityVoxelLayer() {}

void IntensityVoxelLayer::updateFootprint(
  double robot_x, double robot_y, double robot_yaw, double * min_x, double * min_y, double * max_x,
  double * max_y)
{
  if (!footprint_clearing_enabled_) {
    return;
  }

  nav2_costmap_2d::transformFootprint(
    robot_x, robot_y, robot_yaw, getFootprint(), transformed_footprint_);

  for (auto & i : transformed_footprint_) {
    touch(i.x, i.y, min_x, min_y, max_x, max_y);
    addExtraBounds(i.x, i.y, i.x, i.y);
  }

  setConvexPolygonCost(transformed_footprint_, nav2_costmap_2d::FREE_SPACE);
}

void IntensityVoxelLayer::matchSize()
{
  ObstacleLayer::matchSize();
  voxel_grid_.resize(size_x_, size_y_, size_z_);
}

void IntensityVoxelLayer::reset()
{
  ObstacleLayer::reset();
  resetMaps();
}

void IntensityVoxelLayer::resetMaps()
{
  ObstacleLayer::resetMaps();
  voxel_grid_.reset();
}

void IntensityVoxelLayer::updateBounds(
  double robot_x, double robot_y, double robot_yaw, double * min_x, double * min_y, double * max_x,
  double * max_y)
{
  std::lock_guard<Costmap2D::mutex_t> guard(*getMutex());
  // update origin information for rolling costmap publication
  if (rolling_window_) {
    updateOrigin(robot_x - getSizeInMetersX() / 2, robot_y - getSizeInMetersY() / 2);
  }

  // reset maps each iteration
  resetMaps();

  // Revisit last iteration's marked/cleared cells in the master grid as well.
  // resetMaps() only clears this layer; without the old bounds, a disappeared
  // observation leaves its old lethal cell outside LayeredCostmap's update area.
  // Other layers (including static forbidden/unknown cells) are reapplied normally.
  useExtraBounds(min_x, min_y, max_x, max_y);

  // if not enabled, stop here
  if (!enabled_) {
    return;
  }

  // get the marking observations
  bool current = true;
  std::vector<Observation> observations;
  current = getMarkingObservations(observations) && current;

  // A2：消费时有效期重查。now 取本层节点时钟（与 terrain 戳同域）；
  // 入队时曾合法、TF 等待或回调排队后到期的点都不得再标障。
  const int64_t consume_now_ns = [this]() {
    const rclcpp::Time now = clock_->now();
    return static_cast<int64_t>(now.nanoseconds());
  }();
  uint32_t expired_rejected = 0;
  uint32_t marked_points = 0;
  bool expiry_source_ok = true;
  std::map<int64_t, sentry_interfaces::msg::TerrainCloudStatus> statuses;
  if (require_point_expiry_) {
    std::lock_guard<std::mutex> lock(statuses_mutex_);
    if (consume_now_ns < last_consume_ns_) {
      statuses_.clear();
    }
    last_consume_ns_ = consume_now_ns;
    statuses = statuses_;
    // ObstacleLayer::updateCosts must not turn a failed strict check into current
    // merely because a clear/reset service was called.
    was_reset_ = false;
  }
  int64_t newest_observation_ns = 0;

  // update the global current status
  current_ = current;

  // place the new obstacles into a priority queue... each with a priority of zero to begin with
  for (const auto & obs : observations) {
    const int64_t observation_ns = stampNs(obs.cloud_->header.stamp);
    newest_observation_ns = std::max(newest_observation_ns, observation_ns);
    if (require_point_expiry_) {
      const auto paired = statuses.find(observation_ns);
      if (observation_ns > consume_now_ns || paired == statuses.end() ||
        !usableTerrain(paired->second, allow_partial_terrain_) ||
        (paired->second.partial_output && consume_now_ns >= stampNs(paired->second.valid_until))) {
        expired_rejected += obs.cloud_->width;
        continue;
      }
    }
    double sq_obstacle_max_range = obs.obstacle_max_range_ * obs.obstacle_max_range_;
    double sq_obstacle_min_range = obs.obstacle_min_range_ * obs.obstacle_min_range_;

    // A2：逐点到期字段（要求启用时缺失即拒绝整条观察，不静默退回只看帧戳）。
    const bool has_expiry_fields = pb_nav2_costmap_2d::cloudHasExpiryFields(*obs.cloud_);
    bool obs_expiry_usable = true;
    std::unique_ptr<sensor_msgs::PointCloud2ConstIterator<int32_t>> it_expiry_sec;
    std::unique_ptr<sensor_msgs::PointCloud2ConstIterator<uint32_t>> it_expiry_nsec;
    if (require_point_expiry_) {
      if (!has_expiry_fields) {
        expired_rejected += obs.cloud_->width;
        expiry_source_ok = false;
        continue;
      } else {
        try {
          it_expiry_sec =
            std::make_unique<sensor_msgs::PointCloud2ConstIterator<int32_t>>(*obs.cloud_, "t_sec");
          it_expiry_nsec = std::make_unique<sensor_msgs::PointCloud2ConstIterator<uint32_t>>(
            *obs.cloud_, "t_nsec");
        } catch (const std::exception &) {
          obs_expiry_usable = false;
          expiry_source_ok = false;
        }
      }
    }

    sensor_msgs::PointCloud2ConstIterator<float> it_x(*obs.cloud_, "x");
    sensor_msgs::PointCloud2ConstIterator<float> it_y(*obs.cloud_, "y");
    sensor_msgs::PointCloud2ConstIterator<float> it_z(*obs.cloud_, "z");
    sensor_msgs::PointCloud2ConstIterator<float> it_i(*obs.cloud_, "intensity");
    for (; it_x != it_x.end(); ++it_x, ++it_y, ++it_z, ++it_i, increment_optional(it_expiry_sec),
                               increment_optional(it_expiry_nsec)) {
      double px = *it_x, py = *it_y, pz = *it_z;
      if (!std::isfinite(px) || !std::isfinite(py) || !std::isfinite(pz) ||
        !std::isfinite(*it_i)) {
        expiry_source_ok = false;
        continue;
      }

      // if the obstacle is too low/high, we won't add it
      if (pz < min_obstacle_height_ || pz > max_obstacle_height_) {
        continue;
      }

      // if the intensity is not in the range we want, we won't add it
      if (*it_i < min_obstacle_intensity_ || *it_i > max_obstacle_intensity_) {
        continue;
      }

      // A2：实际标记前重查有效期；过期成员不得重新标障。
      if (require_point_expiry_) {
        if (!obs_expiry_usable) {
          expired_rejected++;
          continue;
        }
        const int64_t expiry_ns = (static_cast<int64_t>(**it_expiry_sec) * 1000000000LL) +
                                  static_cast<int64_t>(**it_expiry_nsec);
        if (**it_expiry_sec < 0 || **it_expiry_nsec >= 1000000000U ||
          consume_now_ns >= expiry_ns) {
          expired_rejected++;
          continue;
        }
      }

      // compute the squared distance from the hitpoint to the pointcloud's origin
      double sq_dist = (px - obs.origin_.x) * (px - obs.origin_.x) +
                       (py - obs.origin_.y) * (py - obs.origin_.y) +
                       (pz - obs.origin_.z) * (pz - obs.origin_.z);

      // if the point is far/close enough away... we won't consider it
      if (sq_dist <= sq_obstacle_min_range || sq_dist >= sq_obstacle_max_range) {
        continue;
      }

      // now we need to compute the map coordinates for the observation
      unsigned int mx, my, mz;
      if (pz < origin_z_) {
        if (!worldToMap3D(px, py, origin_z_, mx, my, mz)) {
          continue;
        }
      } else if (!worldToMap3D(px, py, pz, mx, my, mz)) {
        continue;
      }

      // mark the cell in the voxel grid and check if we should also mark it in the costmap
      if (voxel_grid_.markVoxelInMap(mx, my, mz, mark_threshold_)) {
        unsigned int index = getIndex(mx, my);

        costmap_[index] = LETHAL_OBSTACLE;
        marked_points++;
        touch(static_cast<double>(px), static_cast<double>(py), min_x, min_y, max_x, max_y);
        addExtraBounds(px, py, px, py);
      }
    }
  }

  // A2：源级判定——要求字段但缺失、或全部点到期时，该层不得自报 current，
  // 不能把 resetMaps 后的空层当成新观测空闲；本层证据的撤销不影响静态禁行/未知。
  if (require_point_expiry_ && !expiry_source_ok) {
    current_ = false;
  }
  if (require_point_expiry_ && expired_rejected > 0 && marked_points == 0) {
    current_ = false;
  }
  if (require_point_expiry_) {
    sentry_interfaces::msg::TerrainConsumerStatus result;
    result.consumer = consumer_name_;
    result.consumed_at = rclcpp::Time(consume_now_ns);
    result.accepted_points = marked_points;
    result.rejected_points = expired_rejected;
    if (statuses.empty()) {
      current_ = false;
      result.diagnostic = "terrain_status_missing";
    } else {
      const auto & latest = statuses.rbegin()->second;
      result.header = latest.header;
      result.reset_generation = latest.reset_generation;
      result.valid_until = latest.valid_until;
      const int64_t source_ns = stampNs(latest.header.stamp);
      current_ = current_ && usableTerrain(latest, allow_partial_terrain_) && source_ns == newest_observation_ns &&
        consume_now_ns >= source_ns &&
        consume_now_ns - source_ns <= static_cast<int64_t>(terrain_timeout_s_ * 1e9) &&
        consume_now_ns < stampNs(latest.valid_until);
      result.diagnostic = current_ ? (latest.partial_output ? "ok_unknown_regions_blocked" : "ok") :
        "terrain_unpaired_invalid_or_expired";
      if (current_ && latest.partial_output) {
        // Block every costmap cell intersecting an unexplained terrain cell.
        // Unknown masks bypass intensity/height/range filters; they are not
        // fabricated obstacle returns and never authorize a clearing ray.
        const auto & bounds = latest.unknown_bounds;
        for (size_t i = 0; i < bounds.size(); i += 4) {
          if (bounds[i+2] < origin_x_ || bounds[i+3] < origin_y_ ||
            bounds[i] > origin_x_ + size_x_*resolution_ ||
            bounds[i+1] > origin_y_ + size_y_*resolution_) {continue;}
          int x0, y0, x1, y1;
          worldToMapEnforceBounds(bounds[i], bounds[i+1], x0, y0);
          worldToMapEnforceBounds(bounds[i+2], bounds[i+3], x1, y1);
          for (int x = x0; x <= x1; ++x) {
            for (int y = y0; y <= y1; ++y) {costmap_[getIndex(x,y)] = LETHAL_OBSTACLE;}
          }
          const double min_wx = origin_x_ + x0*resolution_;
          const double min_wy = origin_y_ + y0*resolution_;
          const double max_wx = origin_x_ + (x1+1)*resolution_;
          const double max_wy = origin_y_ + (y1+1)*resolution_;
          touch(min_wx, min_wy, min_x, min_y, max_x, max_y);
          touch(max_wx, max_wy, min_x, min_y, max_x, max_y);
          addExtraBounds(min_wx,min_wy,max_wx,max_wy);
        }
      }
    }
    result.usable = current_;
    consumer_pub_->publish(result);
  }
  if (require_point_expiry_ && expired_rejected > 0) {
    RCLCPP_INFO_THROTTLE(
      logger_, *clock_, 5000, "%s: 消费时到期拒绝 %u 点（标记 %u）；源状态 %s，层 current=%s",
      name_.c_str(), expired_rejected, marked_points, expiry_source_ok ? "字段可用" : "字段缺失",
      current_ ? "true" : "false");
  }

  if (publish_voxel_) {
    nav2_msgs::msg::VoxelGrid grid_msg;
    unsigned int size = voxel_grid_.sizeX() * voxel_grid_.sizeY();
    grid_msg.size_x = voxel_grid_.sizeX();
    grid_msg.size_y = voxel_grid_.sizeY();
    grid_msg.size_z = voxel_grid_.sizeZ();
    grid_msg.data.resize(size);
    memcpy(&grid_msg.data[0], voxel_grid_.getData(), size * sizeof(unsigned int));

    grid_msg.origin.x = origin_x_;
    grid_msg.origin.y = origin_y_;
    grid_msg.origin.z = origin_z_;

    grid_msg.resolutions.x = resolution_;
    grid_msg.resolutions.y = resolution_;
    grid_msg.resolutions.z = z_resolution_;
    grid_msg.header.frame_id = global_frame_;
    grid_msg.header.stamp = clock_->now();
    voxel_pub_->publish(grid_msg);
  }

  updateFootprint(robot_x, robot_y, robot_yaw, min_x, min_y, max_x, max_y);
}

void IntensityVoxelLayer::updateOrigin(double new_origin_x, double new_origin_y)
{
  // project the new origin into the grid
  int cell_ox, cell_oy;
  cell_ox = static_cast<int>((new_origin_x - origin_x_) / resolution_);
  cell_oy = static_cast<int>((new_origin_y - origin_y_) / resolution_);

  // update the origin with the appropriate world coordinates
  origin_x_ = origin_x_ + cell_ox * resolution_;
  origin_y_ = origin_y_ + cell_oy * resolution_;
}

}  // namespace pb_nav2_costmap_2d

#include "pluginlib/class_list_macros.hpp"
PLUGINLIB_EXPORT_CLASS(pb_nav2_costmap_2d::IntensityVoxelLayer, nav2_costmap_2d::Layer)
