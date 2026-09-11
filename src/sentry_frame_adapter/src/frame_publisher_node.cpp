#include "sentry_frame_adapter/frame_publisher_node.hpp"

#include <chrono>

#include "geometry_msgs/msg/transform_stamped.hpp"
#include "tf2/LinearMath/Quaternion.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

namespace sentry_frame_adapter
{

FramePublisherNode::FramePublisherNode(const rclcpp::NodeOptions & options)
: Node("frame_publisher_node", options)
{
  parent_frame_ = declare_parameter<std::string>("parent_frame", "fake_yaw_base");
  child_frame_ = declare_parameter<std::string>("child_frame", "big_yaw_link");
  yaw_rad_ = declare_parameter<double>("yaw_rad", 0.0);
  z_offset_m_ = declare_parameter<double>("z_offset_m", 0.20);
  const double publish_rate_hz = declare_parameter<double>("publish_rate_hz", 50.0);

  broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
  const auto period = std::chrono::duration<double>(1.0 / publish_rate_hz);
  timer_ = create_wall_timer(
    std::chrono::duration_cast<std::chrono::nanoseconds>(period),
    [this]() { publishTransform(); });
  publishTransform();
}

void FramePublisherNode::publishTransform()
{
  geometry_msgs::msg::TransformStamped transform;
  transform.header.stamp = now();
  transform.header.frame_id = parent_frame_;
  transform.child_frame_id = child_frame_;
  transform.transform.translation.z = z_offset_m_;

  tf2::Quaternion quaternion;
  quaternion.setRPY(0.0, 0.0, yaw_rad_);
  transform.transform.rotation = tf2::toMsg(quaternion);
  broadcaster_->sendTransform(transform);
}

}  // namespace sentry_frame_adapter
