// Copyright 2026 ITL
// Licensed under the Apache License, Version 2.0.
#ifndef TERRAIN_ANALYSIS__OBSTACLE_CLOUD_INPUT_HPP_
#define TERRAIN_ANALYSIS__OBSTACLE_CLOUD_INPUT_HPP_

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <map>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "sentry_interfaces/msg/obstacle_cloud_status.hpp"
#include "sentry_interfaces/point_provenance.hpp"
#include "terrain_analysis/terrain_validity.hpp"

namespace terrain_analysis {

struct ObstacleCloudFrame {
  bool paired{false};
  bool available{false};
  std::string diagnostic{"obstacle_status_unpaired"};
  uint32_t reset_generation{0};
  int64_t source_frame_ns{0};
  std::vector<TerrainMember> members;
};

// Pairs the fine cloud with the LIO processing watermark.  The fine cloud
// header is the raw measurement watermark, while interval_end is the exact
// registered_scan watermark consumed by Point-LIO.  Using interval_end avoids
// changing LIO synchronization just because a rejected/raw tail point has a
// different measurement time.
class ObstacleCloudInput {
  struct CloudEntry {
    bool valid{false};
    std::string diagnostic{"obstacle_cloud_fields_invalid"};
    std::vector<OutputPoint> points;
  };

public:
  void configure(const rclcpp::Node::SharedPtr &node, bool enabled) {
    enabled_ = enabled;
    cloud_topic_ = node->declare_parameter<std::string>(
        "obstacle_cloud_topic", "registered_scan_obstacles");
    status_topic_ = node->declare_parameter<std::string>(
        "obstacle_cloud_status_topic", "obstacle_cloud_status");
    max_wait_s_ =
        node->declare_parameter<double>("obstacle_cloud_pair_wait_s", 0.2);
    if (!std::isfinite(max_wait_s_) || max_wait_s_ <= 0.0 ||
        max_wait_s_ > 0.3) {
      throw std::invalid_argument(
          "obstacle_cloud_pair_wait_s must be in (0, 0.3]");
    }
    if (!enabled_) {
      return;
    }

    cloud_sub_ = node->create_subscription<sensor_msgs::msg::PointCloud2>(
        cloud_topic_, rclcpp::SensorDataQoS(),
        [this](sensor_msgs::msg::PointCloud2::ConstSharedPtr msg) {
          onCloud(*msg);
        });
    status_sub_ =
        node->create_subscription<sentry_interfaces::msg::ObstacleCloudStatus>(
            status_topic_, 10,
            [this](sentry_interfaces::msg::ObstacleCloudStatus::ConstSharedPtr
                       msg) { onStatus(*msg); });
  }

  void reset()
  {
    cloud_sub_.reset();
    status_sub_.reset();
    statuses_.clear();
    clouds_.clear();
    enabled_ = false;
    generation_seen_ = false;
    generation_ = 0;
  }

  bool enabled() const { return enabled_; }
  double maxWaitSeconds() const { return max_wait_s_; }

  bool ready(int64_t registered_watermark_ns) const {
    if (!enabled_ || registered_watermark_ns <= 0) {
      return false;
    }
    const auto found = statuses_.find(registered_watermark_ns);
    if (found == statuses_.end()) {
      return false;
    }
    const auto &status = found->second;
    const bool metadata_invalid =
        status.header.frame_id != "camera_init" ||
        stampToNs(status.interval_end) != registered_watermark_ns ||
        stampToNs(status.header.stamp) <= 0 ||
        stampToNs(status.interval_start) <= 0 ||
        stampToNs(status.interval_end) < stampToNs(status.interval_start);
    // A terminal producer rejection intentionally has no cloud.  It is ready
    // for fail-closed consumption immediately; waiting would only hide the
    // producer's precise trajectory/startup diagnostic behind "unpaired".
    if (metadata_invalid || !status.healthy || !status.complete || status.degraded) {
      return true;
    }
    return clouds_.find(stampToNs(status.header.stamp)) != clouds_.end();
  }

  ObstacleCloudFrame take(int64_t registered_watermark_ns) {
    ObstacleCloudFrame result;
    if (!enabled_ || registered_watermark_ns <= 0) {
      result.diagnostic = "obstacle_cloud_disabled";
      return result;
    }
    const auto status_it = statuses_.find(registered_watermark_ns);
    if (status_it == statuses_.end()) {
      result.diagnostic = "obstacle_status_unpaired";
      trim();
      return result;
    }
    const auto status = status_it->second;
    result.paired = true;
    result.reset_generation = status.reset_generation;
    result.source_frame_ns = stampToNs(status.interval_start);
    const int64_t cloud_stamp_ns = stampToNs(status.header.stamp);
    const bool metadata_invalid =
        status.header.frame_id != "camera_init" ||
        stampToNs(status.interval_end) != registered_watermark_ns ||
        cloud_stamp_ns <= 0 || stampToNs(status.interval_start) <= 0 ||
        stampToNs(status.interval_end) < stampToNs(status.interval_start);
    if (metadata_invalid) {
      statuses_.erase(status_it);
      result.diagnostic = "obstacle_status_invalid";
      trim();
      return result;
    }
    if (generation_seen_ && status.reset_generation < generation_) {
      statuses_.erase(status_it);
      result.diagnostic = "obstacle_generation_regressed";
      trim();
      return result;
    }
    if (!generation_seen_ || status.reset_generation > generation_) {
      generation_seen_ = true;
      generation_ = status.reset_generation;
    }
    if (!status.healthy || !status.complete || status.degraded) {
      statuses_.erase(status_it);
      clouds_.erase(cloud_stamp_ns);
      result.diagnostic = status.diagnostic.empty() ?
          "obstacle_status_unhealthy" : status.diagnostic;
      trim();
      return result;
    }
    const auto cloud_it = clouds_.find(cloud_stamp_ns);
    if (cloud_it == clouds_.end()) {
      result.paired = false;
      result.diagnostic = "obstacle_cloud_unpaired";
      trim();
      return result;
    }

    const CloudEntry cloud = cloud_it->second;
    statuses_.erase(status_it);
    clouds_.erase(cloud_it);
    if (!cloud.valid) {
      result.diagnostic = cloud.diagnostic;
      trim();
      return result;
    }
    if (cloud.points.empty()) {
      result.diagnostic = "obstacle_cloud_empty";
      trim();
      return result;
    }
    if (cloud.points.size() != status.output_points) {
      result.diagnostic = "obstacle_status_invalid";
      trim();
      return result;
    }

    result.members.reserve(cloud.points.size());
    for (const auto &point : cloud.points) {
      const auto &source = point.origin;
      if (!std::isfinite(point.x) || !std::isfinite(point.y) ||
          !std::isfinite(point.z) || !std::isfinite(point.intensity) ||
          source.measurement_ns < source.frame_ns ||
          source.frame_ns < stampToNs(status.interval_start) ||
          source.measurement_ns > stampToNs(status.header.stamp) ||
          source.index == sentry_interfaces::no_point_identity ||
          source.generation != status.reset_generation ||
          (source.interval_ns != 0 &&
           source.interval_ns != stampToNs(status.interval_start))) {
        result.members.clear();
        result.diagnostic = "obstacle_provenance_invalid";
        trim();
        return result;
      }
      if (point.source_time_ns <= stampToNs(status.header.stamp) ||
          point.source_time_ns <= registered_watermark_ns ||
          point.source_time_ns <= 0) {
        // The producer watermark is not the final consumer watermark.  A
        // healthy cloud can still arrive after one member's lease has reached
        // the registered_scan interval end; accepting only the surviving
        // subset would turn a complete source frame into an implicit partial
        // frame.  Reject the pair atomically instead.
        result.members.clear();
        result.diagnostic = "obstacle_expiry_invalid";
        trim();
        return result;
      }
      TerrainMember member;
      member.x = point.x;
      member.y = point.y;
      member.z = point.z;
      member.source_time_ns = source.measurement_ns;
      member.expiry_ns = point.source_time_ns;
      member.origin = source;
      result.members.push_back(member);
    }
    result.available = true;
    result.diagnostic = "ok";
    trim();
    return result;
  }

private:
  void onCloud(const sensor_msgs::msg::PointCloud2 &cloud) {
    const int64_t stamp = stampToNs(cloud.header.stamp);
    if (stamp <= 0) {
      return;
    }
    CloudEntry entry;
    if (cloud.header.frame_id != "odom") {
      entry.diagnostic = "obstacle_cloud_wrong_frame";
    } else {
      std::vector<OutputPoint> points;
      if (parseTimedCloud(cloud, points)) {
        entry.valid = true;
        entry.diagnostic = "ok";
        entry.points = std::move(points);
      }
    }
    clouds_[stamp] = std::move(entry);
    trim();
  }

  void onStatus(const sentry_interfaces::msg::ObstacleCloudStatus &status) {
    const int64_t interval_end = stampToNs(status.interval_end);
    if (interval_end <= 0 || status.diagnostic == "output_stale") {
      // output_stale is a periodic liveness/watermark record for the latest
      // output, not a new terminal outcome for this source interval.  It must
      // never replace the prior ok or explicit fail-closed terminal status.
      return;
    }
    statuses_[interval_end] = status;
    trim();
  }

  void trim() {
    while (statuses_.size() > 64) {
      statuses_.erase(statuses_.begin());
    }
    while (clouds_.size() > 64) {
      clouds_.erase(clouds_.begin());
    }
  }

  bool enabled_{false};
  bool generation_seen_{false};
  uint32_t generation_{0};
  double max_wait_s_{0.2};
  std::string cloud_topic_;
  std::string status_topic_;
  std::map<int64_t, sentry_interfaces::msg::ObstacleCloudStatus> statuses_;
  std::map<int64_t, CloudEntry> clouds_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_sub_;
  rclcpp::Subscription<sentry_interfaces::msg::ObstacleCloudStatus>::SharedPtr
      status_sub_;
};

} // namespace terrain_analysis

#endif // TERRAIN_ANALYSIS__OBSTACLE_CLOUD_INPUT_HPP_
