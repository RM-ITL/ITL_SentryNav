// Copyright 2024 Polaris Xia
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

#include "pb_nav2_plugins/behaviors/back_up_free_space.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace pb_nav2_behaviors
{

geometry_msgs::msg::Twist velocityForWorldDirection(double direction, double yaw, double speed)
{
  geometry_msgs::msg::Twist velocity;
  velocity.linear.x = std::cos(direction - yaw) * speed;
  velocity.linear.y = std::sin(direction - yaw) * speed;
  return velocity;
}

geometry_msgs::msg::Pose2D projectHolonomicMotion(
  const geometry_msgs::msg::Pose2D & pose, const geometry_msgs::msg::Twist & velocity, double time)
{
  auto projected = pose;
  projected.x +=
    (velocity.linear.x * std::cos(pose.theta) - velocity.linear.y * std::sin(pose.theta)) * time;
  projected.y +=
    (velocity.linear.x * std::sin(pose.theta) + velocity.linear.y * std::cos(pose.theta)) * time;
  return projected;
}

void BackUpFreeSpace::onConfigure()
{
  // 基类构造时预测时长为 0；必须执行配置，不能让碰撞检查的循环始终为空。
  nav2_behaviors::DriveOnHeading<BackUpAction>::onConfigure();
  auto node = node_.lock();
  if (!node) {
    throw std::runtime_error{"Failed to lock node"};
  }

  nav2_util::declare_parameter_if_not_declared(node, "global_frame", rclcpp::ParameterValue("map"));
  nav2_util::declare_parameter_if_not_declared(node, "max_radius", rclcpp::ParameterValue(1.0));
  nav2_util::declare_parameter_if_not_declared(
    node, "service_name", rclcpp::ParameterValue("local_costmap/get_costmap"));
  nav2_util::declare_parameter_if_not_declared(node, "visualize", rclcpp::ParameterValue(false));

  node->get_parameter("global_frame", global_frame_);
  node->get_parameter("max_radius", max_radius_);
  node->get_parameter("service_name", service_name_);
  node->get_parameter("visualize", visualize_);
  nav2_util::declare_parameter_if_not_declared(
    node, behavior_name_ + ".costmap_timeout", rclcpp::ParameterValue(1.0));
  node->get_parameter(behavior_name_ + ".costmap_timeout", costmap_timeout_s_);

  if (
    !std::isfinite(max_radius_) || max_radius_ <= 0.0 || !std::isfinite(simulate_ahead_time_) ||
    simulate_ahead_time_ <= 0.0 || !std::isfinite(costmap_timeout_s_) ||
    costmap_timeout_s_ <= 0.0) {
    throw std::invalid_argument("退让搜索半径、碰撞预测时长和地图超时必须为有限正数");
  }

  costmap_client_ = node->create_client<nav2_msgs::srv::GetCostmap>(service_name_);
  // Humble 的 CostmapSubscriber 保留最后一张图，发布者退出也不使其失效。
  // 检查与 BehaviorServer 碰撞检查器相同的话题，避免在旧缓存上持续退让。
  std::string costmap_topic;
  node->get_parameter_or<std::string>("costmap_topic", costmap_topic, "local_costmap/costmap_raw");
  costmap_watch_sub_ = node->create_subscription<nav2_msgs::msg::Costmap>(
    costmap_topic, rclcpp::QoS(1).transient_local().reliable(),
    [this, clock = node->get_clock()](nav2_msgs::msg::Costmap::ConstSharedPtr msg) {
      const bool stamp_valid =
        msg->header.stamp.sec >= 0 && msg->header.stamp.nanosec < 1000000000U;
      last_costmap_received_ns_ = clock->now().nanoseconds();
      last_costmap_stamp_ns_ =
        stamp_valid ? rclcpp::Time(msg->header.stamp, clock->get_clock_type()).nanoseconds() : 0;
      costmap_valid_ =
        stamp_valid && msg->header.frame_id == global_frame_ && msg->metadata.size_x > 0 &&
        msg->metadata.size_y > 0 &&
        static_cast<uint64_t>(msg->metadata.size_x) * msg->metadata.size_y == msg->data.size() &&
        std::isfinite(msg->metadata.resolution) && msg->metadata.resolution > 0.0;
    });

  if (visualize_) {
    marker_pub_ = node->template create_publisher<visualization_msgs::msg::MarkerArray>(
      "back_up_free_space_markers", 1);
    marker_pub_->on_activate();
  }
}

void BackUpFreeSpace::onCleanup()
{
  costmap_client_.reset();
  costmap_watch_sub_.reset();
  costmap_valid_ = false;
  last_costmap_stamp_ns_ = 0;
  last_costmap_received_ns_ = 0;
  marker_pub_.reset();
}

bool BackUpFreeSpace::costmapIsFresh() const
{
  if (!costmap_valid_) {
    return false;
  }
  const auto now_ns = clock_->now().nanoseconds();
  for (const int64_t stamp_ns : {last_costmap_stamp_ns_.load(), last_costmap_received_ns_.load()}) {
    const double age_s = static_cast<double>(now_ns - stamp_ns) * 1e-9;
    if (stamp_ns <= 0 || age_s < 0.0 || age_s > costmap_timeout_s_) {
      return false;
    }
  }
  return true;
}

nav2_behaviors::Status BackUpFreeSpace::onRun(
  const std::shared_ptr<const BackUpAction::Goal> command)
{
  if (!costmapIsFresh()) {
    RCLCPP_ERROR(logger_, "代价地图缺失、非法或过期，拒绝退让");
    return nav2_behaviors::Status::FAILED;
  }
  if (
    !std::isfinite(command->speed) || command->speed == 0.0 || !std::isfinite(command->target.x) ||
    command->target.y != 0.0 || command->target.z != 0.0) {
    RCLCPP_ERROR(logger_, "退让请求必须给出有限、非零速度和有效的平移距离");
    return nav2_behaviors::Status::FAILED;
  }
  // 代价地图服务消失时及时失败，让 BT 和取消请求可以继续执行。
  if (!costmap_client_->wait_for_service(std::chrono::seconds(1))) {
    RCLCPP_ERROR(logger_, "代价地图服务不可用，拒绝退让");
    return nav2_behaviors::Status::FAILED;
  }

  auto request = std::make_shared<nav2_msgs::srv::GetCostmap::Request>();
  auto result = costmap_client_->async_send_request(request);
  if (result.wait_for(std::chrono::seconds(1)) == std::future_status::timeout) {
    RCLCPP_ERROR(logger_, "Interrupted while waiting for the service. Exiting.");
    return nav2_behaviors::Status::FAILED;
  }

  // get costmap
  auto costmap = result.get()->map;
  if (costmap.header.frame_id != global_frame_) {
    RCLCPP_ERROR(logger_, "代价地图坐标系与退让使用的坐标系不一致，拒绝退让");
    return nav2_behaviors::Status::FAILED;
  }

  if (!nav2_util::getCurrentPose(
        initial_pose_, *tf_, global_frame_, robot_base_frame_, transform_tolerance_)) {
    RCLCPP_ERROR(logger_, "Initial robot pose is not available.");
    return nav2_behaviors::Status::FAILED;
  }

  // get current pose
  geometry_msgs::msg::Pose2D pose;
  pose.x = initial_pose_.pose.position.x;
  pose.y = initial_pose_.pose.position.y;
  pose.theta = tf2::getYaw(initial_pose_.pose.orientation);

  // Find the best direction to back up
  float best_angle = findBestDirection(costmap, pose, -M_PI, M_PI, max_radius_, M_PI / 32.0);
  if (!std::isfinite(best_angle)) {
    RCLCPP_WARN(logger_, "代价地图无有效退让通道，拒绝输出速度");
    return nav2_behaviors::Status::FAILED;
  }

  // Calculate move command
  const auto velocity = velocityForWorldDirection(best_angle, pose.theta, std::abs(command->speed));
  twist_x_ = velocity.linear.x;
  twist_y_ = velocity.linear.y;
  command_x_ = command->target.x;
  command_time_allowance_ = command->time_allowance;

  end_time_ = clock_->now() + command_time_allowance_;

  RCLCPP_WARN(
    logger_, "backing up %f meters towards free space at angle %f", command_x_, best_angle);

  return nav2_behaviors::Status::SUCCEEDED;
}

nav2_behaviors::Status BackUpFreeSpace::onCycleUpdate()
{
  if (!costmapIsFresh()) {
    stopRobot();
    RCLCPP_WARN(logger_, "代价地图停止更新或来源戳失效，停止退让");
    return nav2_behaviors::Status::FAILED;
  }
  rclcpp::Duration time_remaining = end_time_ - clock_->now();
  if (time_remaining.seconds() < 0.0 && command_time_allowance_.seconds() > 0.0) {
    stopRobot();
    RCLCPP_WARN(
      logger_,
      "Exceeded time allowance before reaching the "
      "DriveOnHeading goal - Exiting DriveOnHeading");
    return nav2_behaviors::Status::FAILED;
  }

  geometry_msgs::msg::PoseStamped current_pose;
  if (!nav2_util::getCurrentPose(
        current_pose, *tf_, global_frame_, robot_base_frame_, transform_tolerance_)) {
    RCLCPP_ERROR(logger_, "Current robot pose is not available.");
    stopRobot();
    return nav2_behaviors::Status::FAILED;
  }

  float diff_x = initial_pose_.pose.position.x - current_pose.pose.position.x;
  float diff_y = initial_pose_.pose.position.y - current_pose.pose.position.y;
  float distance = hypot(diff_x, diff_y);

  feedback_->distance_traveled = distance;
  action_server_->publish_feedback(feedback_);

  if (distance >= std::fabs(command_x_)) {
    stopRobot();
    return nav2_behaviors::Status::SUCCEEDED;
  }

  auto cmd_vel = std::make_unique<geometry_msgs::msg::Twist>();
  cmd_vel->linear.y = twist_y_;
  cmd_vel->linear.x = twist_x_;

  geometry_msgs::msg::Pose2D pose;
  pose.x = current_pose.pose.position.x;
  pose.y = current_pose.pose.position.y;
  pose.theta = tf2::getYaw(current_pose.pose.orientation);

  if (!isCollisionFree(distance, cmd_vel.get(), pose)) {
    stopRobot();
    RCLCPP_WARN(logger_, "Collision Ahead - Exiting DriveOnHeading");
    return nav2_behaviors::Status::FAILED;
  }

  vel_pub_->publish(std::move(cmd_vel));

  return nav2_behaviors::Status::RUNNING;
}

bool BackUpFreeSpace::isCollisionFree(
  const double & distance, geometry_msgs::msg::Twist * cmd_vel, geometry_msgs::msg::Pose2D & pose)
{
  if (!collision_checker_ || !std::isfinite(cycle_frequency_) || cycle_frequency_ <= 0.0) {
    return false;
  }
  const double speed = std::hypot(cmd_vel->linear.x, cmd_vel->linear.y);
  if (!std::isfinite(speed) || speed <= 0.0) {
    return false;
  }
  const double horizon =
    std::min(simulate_ahead_time_, std::max(0.0, std::abs(command_x_) - distance) / speed);
  const int steps = static_cast<int>(std::ceil(horizon * cycle_frequency_));
  // 原基类只沿 linear.x 预测；全向退让必须同时使用 linear.y，并检查预测终点。
  for (int index = 0; index <= steps; ++index) {
    const double time = std::min(horizon, index / cycle_frequency_);
    const auto projected = projectHolonomicMotion(pose, *cmd_vel, time);
    if (!collision_checker_->isCollisionFree(projected, index == 0)) {
      return false;
    }
  }
  return true;
}

float BackUpFreeSpace::findBestDirection(
  const nav2_msgs::msg::Costmap & costmap, geometry_msgs::msg::Pose2D pose, float start_angle,
  float end_angle, float radius, float angle_increment)
{
  const float invalid = std::numeric_limits<float>::quiet_NaN();
  const double resolution = costmap.metadata.resolution;
  const double origin_x = costmap.metadata.origin.position.x;
  const double origin_y = costmap.metadata.origin.position.y;
  const auto size_x = costmap.metadata.size_x;
  const auto size_y = costmap.metadata.size_y;
  const double span = static_cast<double>(end_angle) - start_angle;
  if (
    !std::isfinite(resolution) || resolution <= 0.0 || !std::isfinite(origin_x) ||
    !std::isfinite(origin_y) || !std::isfinite(pose.x) || !std::isfinite(pose.y) ||
    !std::isfinite(radius) || radius <= 0.0 || !std::isfinite(angle_increment) ||
    angle_increment <= 0.0 || !std::isfinite(span) || span <= 0.0 || span > 2.0 * M_PI + 1e-4 ||
    size_x == 0 || size_y == 0 || static_cast<uint64_t>(size_x) * size_y != costmap.data.size()) {
    return invalid;
  }
  const double angle_count = std::ceil(span / angle_increment);
  const double ray_steps = std::ceil(radius / resolution);
  if (angle_count > 4096 || ray_steps > 100000) {
    return invalid;
  }
  const int count = static_cast<int>(angle_count);
  const double step = span / count;
  std::vector<bool> safe(count, true);
  for (int index = 0; index < count; ++index) {
    const double angle = start_angle + index * step;
    for (int sample = 0; sample <= static_cast<int>(ray_steps); ++sample) {
      const double range = std::min(static_cast<double>(radius), sample * resolution);
      const double x = (pose.x + range * std::cos(angle) - origin_x) / resolution;
      const double y = (pose.y + range * std::sin(angle) - origin_y) / resolution;
      if (
        x < 0.0 || y < 0.0 || x >= size_x || y >= size_y ||
        costmap.data[static_cast<size_t>(x) + static_cast<size_t>(y) * size_x] >= 253) {
        safe[index] = false;
        break;
      }
    }
  }
  // 环形搜索把跨越 -pi/pi 的同一通道合并；没有通道时不得回落到 0 度。
  const bool circular = std::abs(span - 2.0 * M_PI) < 1e-4;
  int run = 0;
  int best_run = 0;
  int best_end = 0;
  for (int index = 0; index < count * (circular ? 2 : 1); ++index) {
    run = safe[index % count] ? std::min(run + 1, count) : 0;
    if (run > best_run) {
      best_run = run;
      best_end = index;
    }
  }
  if (best_run == 0) {
    return invalid;
  }
  const double first = start_angle + (best_end + 1 - best_run) * step;
  const double last = start_angle + best_end * step;
  const double best = (first + last) / 2.0;
  if (visualize_) {
    visualize(pose, radius, first, last);
  }
  return static_cast<float>(std::atan2(std::sin(best), std::cos(best)));
}

std::vector<geometry_msgs::msg::Point> BackUpFreeSpace::gatherFreePoints(
  const nav2_msgs::msg::Costmap & costmap, geometry_msgs::msg::Pose2D pose, float radius)
{
  std::vector<geometry_msgs::msg::Point> results;
  for (unsigned int i = 0; i < costmap.metadata.size_x; i++) {
    for (unsigned int j = 0; j < costmap.metadata.size_y; j++) {
      auto idx = i + j * costmap.metadata.size_x;
      auto x = i * costmap.metadata.resolution + costmap.metadata.origin.position.x;
      auto y = j * costmap.metadata.resolution + costmap.metadata.origin.position.y;
      if (std::hypot(x - pose.x, y - pose.y) <= radius && costmap.data[idx] == 0) {
        geometry_msgs::msg::Point p;
        p.x = x;
        p.y = y;
        results.push_back(p);
      }
    }
  }
  return results;
}

void BackUpFreeSpace::visualize(
  geometry_msgs::msg::Pose2D pose, float radius, float first_safe_angle, float last_unsafe_angle)
{
  visualization_msgs::msg::MarkerArray markers;

  visualization_msgs::msg::Marker sector_marker;
  sector_marker.header.frame_id = global_frame_;
  sector_marker.header.stamp = clock_->now();
  sector_marker.ns = "direction";
  sector_marker.id = 0;
  sector_marker.type = visualization_msgs::msg::Marker::TRIANGLE_LIST;
  sector_marker.action = visualization_msgs::msg::Marker::ADD;
  sector_marker.scale.x = 1.0;
  sector_marker.scale.y = 1.0;
  sector_marker.scale.z = 1.0;
  sector_marker.color.r = 0.0f;
  sector_marker.color.g = 1.0f;
  sector_marker.color.b = 0.0f;
  sector_marker.color.a = 0.2f;

  const float angle_step = 0.05f;
  for (float angle = first_safe_angle; angle <= last_unsafe_angle; angle += angle_step) {
    const float next_angle = std::min(angle + angle_step, last_unsafe_angle);

    geometry_msgs::msg::Point origin;
    origin.x = pose.x;
    origin.y = pose.y;
    origin.z = 0.0;

    geometry_msgs::msg::Point p1;
    p1.x = pose.x + radius * std::cos(angle);
    p1.y = pose.y + radius * std::sin(angle);
    p1.z = 0.0;

    geometry_msgs::msg::Point p2;
    p2.x = pose.x + radius * std::cos(next_angle);
    p2.y = pose.y + radius * std::sin(next_angle);
    p2.z = 0.0;

    sector_marker.points.push_back(origin);
    sector_marker.points.push_back(p1);
    sector_marker.points.push_back(p2);
  }
  markers.markers.push_back(sector_marker);

  auto create_arrow = [&](float angle, int id, float r, float g, float b) {
    visualization_msgs::msg::Marker arrow;
    arrow.header.frame_id = global_frame_;
    arrow.header.stamp = clock_->now();
    arrow.ns = "direction";
    arrow.id = id;
    arrow.type = visualization_msgs::msg::Marker::ARROW;
    arrow.action = visualization_msgs::msg::Marker::ADD;
    arrow.scale.x = 0.05;
    arrow.scale.y = 0.1;
    arrow.scale.z = 0.1;
    arrow.color.r = r;
    arrow.color.g = g;
    arrow.color.b = b;
    arrow.color.a = 1.0;

    geometry_msgs::msg::Point start;
    start.x = pose.x;
    start.y = pose.y;
    start.z = 0.0;

    geometry_msgs::msg::Point end;
    end.x = start.x + radius * std::cos(angle);
    end.y = start.y + radius * std::sin(angle);
    end.z = 0.0;

    arrow.points.push_back(start);
    arrow.points.push_back(end);
    return arrow;
  };

  markers.markers.push_back(create_arrow(first_safe_angle, 1, 0.0f, 0.0f, 1.0f));
  markers.markers.push_back(create_arrow(last_unsafe_angle, 2, 0.0f, 0.0f, 1.0f));

  const float best_angle = (first_safe_angle + last_unsafe_angle) / 2.0f;
  markers.markers.push_back(create_arrow(best_angle, 3, 0.0f, 1.0f, 0.0f));

  marker_pub_->publish(markers);
}

}  // namespace pb_nav2_behaviors

#include "pluginlib/class_list_macros.hpp"
PLUGINLIB_EXPORT_CLASS(pb_nav2_behaviors::BackUpFreeSpace, nav2_core::Behavior)
