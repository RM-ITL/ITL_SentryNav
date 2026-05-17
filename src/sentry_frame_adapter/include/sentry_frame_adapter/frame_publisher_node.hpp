#ifndef SENTRY_FRAME_ADAPTER__FRAME_PUBLISHER_NODE_HPP_
#define SENTRY_FRAME_ADAPTER__FRAME_PUBLISHER_NODE_HPP_

#include <memory>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "tf2_ros/transform_broadcaster.h"

namespace sentry_frame_adapter
{

class FramePublisherNode : public rclcpp::Node
{
public:
  explicit FramePublisherNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

private:
  void publishTransform();

  std::string parent_frame_;
  std::string child_frame_;
  double yaw_rad_{0.0};
  double z_offset_m_{0.20};
  std::unique_ptr<tf2_ros::TransformBroadcaster> broadcaster_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace sentry_frame_adapter

#endif  // SENTRY_FRAME_ADAPTER__FRAME_PUBLISHER_NODE_HPP_
