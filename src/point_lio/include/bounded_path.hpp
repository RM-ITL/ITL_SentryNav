#pragma once

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <stdexcept>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav_msgs/msg/path.hpp>

namespace point_lio
{

// Diagnostic history only. Never feeds odometry, registration, or the estimator.
// Bound both the retained samples and the rate of serializing the whole history.
class BoundedPath
{
public:
  using Clock = std::chrono::steady_clock;
  static constexpr std::size_t kMaxPoses = 1000;
  static constexpr auto kPublishPeriod = std::chrono::milliseconds(200);

  explicit BoundedPath(
    std::size_t max_poses = kMaxPoses, Clock::duration period = kPublishPeriod)
  : max_poses_(max_poses), period_(period)
  {
    if (max_poses_ == 0 || period_ <= Clock::duration::zero()) {
      throw std::invalid_argument("Diagnostic path capacity and publish period must be positive");
    }
  }

  bool update(
    const geometry_msgs::msg::PoseStamped & pose, Clock::time_point now,
    nav_msgs::msg::Path & output)
  {
    if (pose.header.stamp.sec < 0 || pose.header.stamp.nanosec >= 1000000000U ||
      pose.header.frame_id.empty())
    {
      return false;
    }
    const auto stamp_ns = static_cast<std::int64_t>(pose.header.stamp.sec) * 1000000000LL +
      pose.header.stamp.nanosec;
    if (!poses_.empty() &&
      (stamp_ns < last_stamp_ns_ || pose.header.frame_id != poses_.back().header.frame_id))
    {
      // Do not connect different measurement epochs/frames into a fictitious path.
      // Keep the steady deadline: replay/clock jumps must not bypass the rate bound.
      poses_.clear();
    }
    if (!poses_.empty() && stamp_ns == last_stamp_ns_) {
      poses_.back() = pose;
    } else {
      poses_.push_back(pose);
      if (poses_.size() > max_poses_) {
        poses_.pop_front();
      }
    }
    last_stamp_ns_ = stamp_ns;
    if (published_ && now - last_publication_ < period_) {
      return false;
    }
    output.header = pose.header;  // Measurement time, not the publication wall time.
    output.poses.assign(poses_.begin(), poses_.end());
    last_publication_ = now;
    published_ = true;
    return true;
  }

  std::size_t size() const {return poses_.size();}

private:
  const std::size_t max_poses_;
  const Clock::duration period_;
  std::deque<geometry_msgs::msg::PoseStamped> poses_;
  std::int64_t last_stamp_ns_{0};
  Clock::time_point last_publication_{};
  bool published_{false};
};

}  // namespace point_lio
