// Copyright 2026 ITL
// Licensed under the Apache License, Version 2.0.
#ifndef POINT_LIO__OBSTACLE_CLOUD_HPP_
#define POINT_LIO__OBSTACLE_CLOUD_HPP_

#include <algorithm>
#include <chrono>
#include <deque>
#include <memory>
#include <string>
#include <vector>

#include <Eigen/Geometry>

#include "rclcpp/rclcpp.hpp"
#include "obstacle_types.hpp"
#include "sentry_interfaces/msg/obstacle_cloud_status.hpp"
#include "sentry_interfaces/point_provenance.hpp"

namespace point_lio_obstacles
{
struct Pose
{
  Eigen::Quaterniond rotation{Eigen::Quaterniond::Identity()};
  Eigen::Vector3d translation{Eigen::Vector3d::Zero()};
  Eigen::Vector3d velocity{Eigen::Vector3d::Zero()};
  Eigen::Vector3d angular_velocity{Eigen::Vector3d::Zero()};
  bool finite() const
  {
    return rotation.coeffs().allFinite() && translation.allFinite() &&
           velocity.allFinite() && angular_velocity.allFinite() &&
           std::abs(rotation.norm() - 1.0) < 1e-5;
  }
};

struct Anchor
{
  int64_t ns;
  Pose prior, posterior;
};

class Trajectory
{
public:
  int64_t max_gap_ns{20000000};
  int64_t history_ns{1000000000LL};
  size_t max_anchors{20000};
  std::deque<Anchor> anchors;
  size_t verified_prediction_segments{0};

  bool addPrediction(int64_t ns, const Pose & prior, const Pose & posterior)
  {
    if (!anchors.empty() && ns - anchors.back().ns > max_gap_ns &&
      ns - anchors.back().ns <= 100000000LL) {
      const auto left = anchors.back();
      const double dt = (ns - left.ns) * 1e-9;
      const auto propagate = [&](double seconds) {
          Pose pose = left.posterior;
          const double angle = pose.angular_velocity.norm() * seconds;
          if (angle > 1e-12) {
            pose.rotation = pose.rotation * Eigen::Quaterniond(Eigen::AngleAxisd(
              angle, pose.angular_velocity.normalized()));
          }
          pose.translation += pose.velocity * seconds;
          return pose;
        };
      const Pose predicted = propagate(dt);
      // get_f_output + IKFoM::oplus uses p += v*dt and R *= Exp(omega*dt).
      // Only reconstruct a longer segment after its actual right PRIOR agrees
      // with that read-only prediction. Missing/ambiguous segments stay gaps.
      if (left.posterior.angular_velocity.norm() * dt < M_PI &&
        (predicted.translation - prior.translation).norm() < 1e-5 &&
        predicted.rotation.angularDistance(prior.rotation) < 1e-5) {
        const int64_t pieces = (ns - left.ns + max_gap_ns - 1) / max_gap_ns;
        for (int64_t i = 1; i < pieces; ++i) {
          const int64_t middle = left.ns + (ns-left.ns) * i / pieces;
          const Pose pose = propagate((middle-left.ns) * 1e-9);
          if (!add(middle, pose, pose)) {return false;}
        }
        ++verified_prediction_segments;
      }
    }
    return add(ns, prior, posterior);
  }

  bool add(int64_t ns, const Pose & prior, const Pose & posterior)
  {
    if (ns <= 0 || !prior.finite() || !posterior.finite() ||
      (!anchors.empty() && ns < anchors.back().ns)) {return false;}
    if (!anchors.empty() && ns == anchors.back().ns) {
      // Several corrections at one instant: retain its original prior and final posterior.
      anchors.back().posterior = posterior;
    } else {
      anchors.push_back({ns, prior, posterior});
    }
    while (anchors.size() > max_anchors ||
      (!anchors.empty() && ns - anchors.front().ns > history_ns)) {
      anchors.pop_front();
    }
    return true;
  }

  bool lookup(int64_t ns, Pose & result) const
  {
    const auto right = std::lower_bound(anchors.begin(), anchors.end(), ns,
      [](const Anchor & anchor, int64_t value) {return anchor.ns < value;});
    if (right == anchors.end()) {return false;}
    if (right->ns == ns) {result = right->posterior; return true;}
    if (right == anchors.begin()) {return false;}
    const auto & left = *std::prev(right);
    if (right->ns - left.ns > max_gap_ns) {return false;}
    const double fraction = static_cast<double>(ns - left.ns) / (right->ns - left.ns);
    result.rotation = left.posterior.rotation.slerp(fraction, right->prior.rotation);
    result.translation = left.posterior.translation + fraction *
      (right->prior.translation - left.posterior.translation);
    return result.finite();
  }
};

class Branch
{
public:
  Trajectory trajectory;
  Pose lidar_in_imu;

  Branch(const rclcpp::Node::SharedPtr & node, double wait_s, double age_s)
  : node_(node), wait_s_(wait_s), age_ns_(static_cast<int64_t>(age_s * 1e9))
  {
    cloud_pub_ = node_->create_publisher<sensor_msgs::msg::PointCloud2>("cloud_registered_obstacles", 10);
    status_pub_ = node_->create_publisher<sentry_interfaces::msg::ObstacleCloudStatus>(
      "obstacle_cloud_status", 10);
    status_.header.frame_id = "camera_init";
    status_.degraded = true;
    status_.diagnostic = "awaiting_complete_trajectory";
    // Diagnostic-only evidence for offline ray consistency. Keep the ordinary
    // fine-cloud wire layout and all production consumers unchanged.
    if (node_->declare_parameter<bool>("debug.obstacle_rays", false)) {
      rays_pub_ = node_->create_publisher<sensor_msgs::msg::PointCloud2>(
        "cloud_registered_obstacle_rays", 10);
    }
  }

  void reset(const std::string & reason)
  {
    // Close every submitted source interval before changing generations. A
    // reset is an explicit rejection, not permission to silently lose work.
    while (!pending_.empty()) {
      reject(*pending_.front().frame, reason);
      pending_.pop_front();
    }
    trajectory.anchors.clear();
    ++generation_;
    last_source_ns_ = 0;
    const auto dropped = status_.dropped_frames;
    status_ = sentry_interfaces::msg::ObstacleCloudStatus{};
    status_.header.frame_id = "camera_init";
    status_.reset_generation = generation_;
    status_.dropped_frames = dropped;
    status_.healthy = false;
    status_.complete = false;
    status_.degraded = true;
    status_.diagnostic = reason;
  }

  void submit(
    const std::shared_ptr<Frame> & frame, double start, const rclcpp::Time & registered_stamp)
  {
    if (!frame) {return;}
    if (!std::isfinite(start) || registered_stamp.nanoseconds() < frame->frame_ns ||
      std::abs(start - frame->frame_ns * 1e-9) > 1e-6) {
      reject(*frame, "processing_interval_mismatch");
      return;
    }
    frame->interval_start_ns = frame->frame_ns;
    // Pair with the exact serialized primary-cloud stamp. Rounding epoch
    // seconds * 1e9 differs from get_ros_time's split seconds conversion by
    // tens/hundreds of nanoseconds and makes strict downstream pairing fail.
    frame->interval_end_ns = registered_stamp.nanoseconds();
    if (frame->frame_ns <= last_source_ns_) {
      reject(*frame, "duplicate_or_old_source");
      return;
    }
    last_source_ns_ = frame->frame_ns;
    if (!frame->valid || pending_.size() >= 8) {
      reject(*frame, frame->valid ? "pending_overflow" : frame->diagnostic);
      return;
    }
    pending_.push_back({frame, std::chrono::steady_clock::now(), generation_});
  }

  void record(double time, const Pose & prior, const Pose & posterior, bool predicted = false)
  {
    if (!std::isfinite(time) || time <= 0.0 || time >= 2147483648.0) {
      reset("trajectory_time_invalid");
      return;
    }
    const int64_t ns = static_cast<int64_t>(std::llround(time * 1e9));
    if (!(predicted ? trajectory.addPrediction(ns, prior, posterior) : trajectory.add(ns, prior, posterior))) {
      const bool regressed = !trajectory.anchors.empty() && ns < trajectory.anchors.back().ns;
      RCLCPP_WARN(node_->get_logger(),
        "fine trajectory rejected anchor=%ld previous=%ld predicted=%d finite=%d pending=%zu",
        ns, trajectory.anchors.empty() ? 0L : trajectory.anchors.back().ns,
        predicted, prior.finite() && posterior.finite(), pending_.size());
      reset(regressed ? "trajectory_time_regressed" : "trajectory_pose_invalid");
    }
  }

  void pump()
  {
    const int64_t now = node_->now().nanoseconds();
    if (now < last_clock_ns_) {reset("clock_rewind");}
    last_clock_ns_ = now;
    while (!pending_.empty()) {
      auto & pending = pending_.front();
      const auto & frame = *pending.frame;
      const auto start = std::chrono::steady_clock::now();
      const double waiting = std::chrono::duration<double>(start - pending.arrived).count();
      const int64_t trajectory_end = trajectory.anchors.empty() ? 0 : trajectory.anchors.back().ns;
      if ((trajectory_end < frame.newest_ns || trajectory_end == pending.last_attempt_ns) &&
        waiting < wait_s_ && now - frame.newest_ns <= age_ns_) {break;}
      pending.last_attempt_ns = trajectory_end;
      std::vector<sentry_interfaces::ProvenancePoint> world;
      world.reserve(frame.points.size());
      std::vector<std::array<float, 3>> ray_origins;
      if (rays_pub_) {ray_origins.reserve(frame.points.size());}
      uint32_t missing = 0;
      for (auto point : frame.points) {
        Pose pose;
        if (!trajectory.lookup(point.source.measurement_ns, pose)) {++missing; continue;}
        const Eigen::Vector3d xyz = pose.rotation *
          (lidar_in_imu.rotation * Eigen::Vector3d(point.x, point.y, point.z) +
          lidar_in_imu.translation) + pose.translation;
        if (!xyz.allFinite()) {++missing; continue;}
        point.x = xyz.x(); point.y = xyz.y(); point.z = xyz.z();
        point.source.generation = pending.generation;
        point.source.interval_ns = frame.interval_start_ns;
        world.push_back(point);
        if (rays_pub_) {
          const Eigen::Vector3d origin = pose.rotation * lidar_in_imu.translation + pose.translation;
          ray_origins.push_back({static_cast<float>(origin.x()),
            static_cast<float>(origin.y()), static_cast<float>(origin.z())});
        }
      }
      if (missing && waiting < wait_s_ && now - frame.newest_ns <= age_ns_) {
        status_.missing_trajectory_points = missing;
        break;  // Never publish a partially covered cloud as complete.
      }
      if (missing || now < frame.newest_ns || now - frame.newest_ns > age_ns_ ||
        pending.generation != generation_) {
        const bool trajectory_unavailable = trajectory.anchors.empty();
        const bool missing_start = !trajectory_unavailable &&
          frame.oldest_ns < trajectory.anchors.front().ns;
        const bool missing_tail = !trajectory_unavailable && trajectory_end < frame.newest_ns;
        reject(frame, missing ? (trajectory_unavailable ? "trajectory_not_initialized" :
          (missing_start ? "trajectory_uncovered_start" :
          (missing_tail ? "trajectory_uncovered_tail" : "trajectory_gap"))) :
          "source_stale_or_future", missing);
      } else {
        fillStatus(frame);
        status_.healthy = status_.complete = true;
        status_.degraded = false;
        status_.diagnostic = "ok";
        for (auto & point : world) {
          // Carry the producer-owned fine-cloud lease through PointCloud2.
          point.expiry_ns = point.source.measurement_ns + age_ns_;
        }
        status_.output_points = world.size();
        status_.processing_ms = std::chrono::duration<double, std::milli>(
          std::chrono::steady_clock::now() - start).count();
        const auto cloud = sentry_interfaces::provenanceCloud(world, status_.header);
        cloud_pub_->publish(cloud);
        if (rays_pub_) {
          auto rays = cloud;
          const char * names[] = {"ray_x", "ray_y", "ray_z"};
          for (uint32_t i = 0; i < 3; ++i) {
            sensor_msgs::msg::PointField field;
            field.name = names[i]; field.offset = cloud.point_step + 4 * i;
            field.datatype = sensor_msgs::msg::PointField::FLOAT32; field.count = 1;
            rays.fields.push_back(field);
          }
          rays.point_step = cloud.point_step + 12;
          rays.row_step = rays.point_step * rays.width;
          rays.data.resize(rays.row_step);
          for (size_t i = 0; i < world.size(); ++i) {
            auto * destination = rays.data.data() + i * rays.point_step;
            std::memcpy(destination, cloud.data.data() + i * cloud.point_step, cloud.point_step);
            std::memcpy(destination + cloud.point_step, ray_origins[i].data(), 12);
          }
          rays_pub_->publish(rays);
        }
        status_pub_->publish(status_);
      }
      pending_.pop_front();
    }
    const auto stamp = status_.header.stamp;
    const int64_t source = static_cast<int64_t>(stamp.sec) * 1000000000LL + stamp.nanosec;
    if (!source || now < source || now - source > age_ns_) {
      status_.healthy = false;
      status_.degraded = true;
      status_.diagnostic = "output_stale";
    }
    status_.pending_frames = pending_.size();
    if (now - last_status_ns_ >= 100000000LL) {
      status_pub_->publish(status_);
      last_status_ns_ = now;
    }
  }

private:
  struct Pending
  {
    std::shared_ptr<Frame> frame;
    std::chrono::steady_clock::time_point arrived;
    uint32_t generation;
    int64_t last_attempt_ns{0};
  };
  void fillStatus(const Frame & frame)
  {
    status_.header.stamp = sentry_interfaces::provenanceStamp(frame.newest_ns);
    status_.reset_generation = generation_;
    status_.input_points = frame.points.size();
    status_.output_points = status_.missing_trajectory_points = 0;
    status_.interval_start = sentry_interfaces::provenanceStamp(frame.interval_start_ns);
    status_.interval_end = sentry_interfaces::provenanceStamp(frame.interval_end_ns);
    status_.oldest_measurement = sentry_interfaces::provenanceStamp(frame.oldest_ns);
  }
  void reject(const Frame & frame, const std::string & reason, uint32_t missing = 0)
  {
    fillStatus(frame);
    ++status_.dropped_frames;
    status_.healthy = status_.complete = false;
    status_.degraded = true;
    status_.diagnostic = reason;
    status_.missing_trajectory_points = missing;
    if (missing) {
      int64_t left_ns = 0, right_ns = 0, missed_ns = 0;
      for (const auto & point : frame.points) {
        Pose pose;
        if (trajectory.lookup(point.source.measurement_ns, pose)) {continue;}
        missed_ns = point.source.measurement_ns;
        const auto right = std::lower_bound(trajectory.anchors.begin(), trajectory.anchors.end(), missed_ns,
          [](const Anchor & anchor, int64_t ns) {return anchor.ns < ns;});
        if (right != trajectory.anchors.end()) {right_ns = right->ns;}
        if (right != trajectory.anchors.begin()) {left_ns = std::prev(right)->ns;}
        break;
      }
      RCLCPP_WARN(node_->get_logger(), "fine rejection source=%ld missing=%u range=%ld..%ld trajectory=%ld..%ld reason=%s",
        frame.frame_ns, missing, frame.oldest_ns, frame.newest_ns,
        trajectory.anchors.empty() ? 0 : trajectory.anchors.front().ns,
        trajectory.anchors.empty() ? 0 : trajectory.anchors.back().ns, reason.c_str());
      RCLCPP_WARN(node_->get_logger(), "fine gap point=%ld left=%ld right=%ld", missed_ns, left_ns, right_ns);
    }
    status_pub_->publish(status_);
  }
  rclcpp::Node::SharedPtr node_;
  double wait_s_;
  int64_t age_ns_, last_source_ns_{0}, last_clock_ns_{0}, last_status_ns_{0};
  uint32_t generation_{0};
  std::deque<Pending> pending_;
  sentry_interfaces::msg::ObstacleCloudStatus status_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_pub_, rays_pub_;
  rclcpp::Publisher<sentry_interfaces::msg::ObstacleCloudStatus>::SharedPtr status_pub_;
};
}  // namespace point_lio_obstacles
#endif
