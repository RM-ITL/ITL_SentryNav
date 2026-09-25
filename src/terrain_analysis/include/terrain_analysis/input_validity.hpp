// Copyright 2026 ITL
// Licensed under the Apache License, Version 2.0.
#ifndef TERRAIN_ANALYSIS__INPUT_VALIDITY_HPP_
#define TERRAIN_ANALYSIS__INPUT_VALIDITY_HPP_

#include <chrono>
#include <map>
#include <string>
#include "rclcpp/rclcpp.hpp"
#include "sentry_interfaces/msg/obstacle_cloud_status.hpp"
#include "terrain_analysis/terrain_validity.hpp"

namespace terrain_analysis
{
class InputValidity
{
public:
  void configure(const rclcpp::Node::SharedPtr & node)
  {
    const auto mode = node->declare_parameter<std::string>("input_time_basis", "registered");
    if (mode != "registered" && mode != "measurement") {
      throw std::invalid_argument("input_time_basis must be registered or measurement");
    }
    measurement = mode == "measurement";
    if (measurement) {
      subscription_ = node->create_subscription<sentry_interfaces::msg::ObstacleCloudStatus>(
        "obstacle_cloud_status", 10,
        [this](sentry_interfaces::msg::ObstacleCloudStatus::ConstSharedPtr msg) {
          if (msg->header.frame_id != "camera_init" || msg->diagnostic == "output_stale") {return;}
          const int64_t stamp = stampToNs(msg->header.stamp);
          if (!statuses_.empty() && msg->reset_generation < statuses_.rbegin()->second.reset_generation) {
            return;
          }
          if (!statuses_.empty() && msg->reset_generation > statuses_.rbegin()->second.reset_generation) {
            statuses_.clear();
          }
          statuses_[stamp] = *msg;
          while (statuses_.size() > 32) {statuses_.erase(statuses_.begin());}
        });
    }
  }

  std::vector<TerrainMember> decode(const sensor_msgs::msg::PointCloud2 & cloud)
  {
    started_ = std::chrono::steady_clock::now();
    stamp_ns_ = stampToNs(cloud.header.stamp);
    fields_valid_ = cloud.header.frame_id == "odom" && stamp_ns_ > 0;
    std::vector<TerrainMember> members;
    if (!fields_valid_) {return members;}
    if (measurement) {
      std::vector<sentry_interfaces::ProvenancePoint> source;
      fields_valid_ = sentry_interfaces::parseProvenanceCloud(cloud, source);
      if (!fields_valid_) {return members;}
      point_count_ = source.size();
      source_frame_ns = stamp_ns_;
      if (!source.empty()) {
        generation = source.front().source.generation;
        source_frame_ns = source.front().source.frame_ns;
      }
      for (const auto & point : source) {
        if (point.source.generation != generation || point.source.frame_ns <= 0 ||
          point.source.index == sentry_interfaces::no_point_identity ||
          point.source.measurement_ns < point.source.frame_ns ||
          point.source.measurement_ns > stamp_ns_) {
          fields_valid_ = false;
          members.clear();
          return members;
        }
        members.push_back({point.x, point.y, point.z, point.source.measurement_ns, point.source});
      }
    } else {
      try {
        sensor_msgs::PointCloud2ConstIterator<float> x(cloud, "x"), y(cloud, "y"), z(cloud, "z");
        for (; x != x.end(); ++x, ++y, ++z) {
          if (std::isfinite(*x) && std::isfinite(*y) && std::isfinite(*z)) {
            members.push_back({*x, *y, *z, stamp_ns_, {}});
          }
        }
      } catch (const std::exception &) {
        fields_valid_ = false;
        members.clear();
      }
    }
    return members;
  }

  bool waiting() const
  {
    return measurement && fields_valid_ && !statuses_.count(stamp_ns_) &&
           std::chrono::steady_clock::now() - started_ < std::chrono::milliseconds(50);
  }

  bool usable(int64_t now_ns) const
  {
    if (!fields_valid_) {return false;}
    if (!measurement) {return true;}
    const auto found = statuses_.find(stamp_ns_);
    if (found == statuses_.end()) {return false;}
    const auto & status = found->second;
    return status.healthy && status.complete && !status.degraded && status.output_points == point_count_ &&
           status.reset_generation == generation && now_ns >= stamp_ns_ &&
           now_ns - stamp_ns_ <= 300000000LL;
  }

  void reset()
  {
    subscription_.reset();
    statuses_.clear();
    fields_valid_ = true;
    stamp_ns_ = 0;
    point_count_ = 0;
    generation = 0;
    source_frame_ns = 0;
  }

  bool measurement{false};
  uint32_t generation{0};
  int64_t source_frame_ns{0};
private:
  bool fields_valid_{true};
  int64_t stamp_ns_{0};
  size_t point_count_{0};
  std::chrono::steady_clock::time_point started_;
  std::map<int64_t, sentry_interfaces::msg::ObstacleCloudStatus> statuses_;
  rclcpp::Subscription<sentry_interfaces::msg::ObstacleCloudStatus>::SharedPtr subscription_;
};
}
#endif
