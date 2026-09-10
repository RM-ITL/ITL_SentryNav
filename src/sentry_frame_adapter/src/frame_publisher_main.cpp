#include "sentry_frame_adapter/frame_publisher_node.hpp"

#include "rclcpp/rclcpp.hpp"

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<sentry_frame_adapter::FramePublisherNode>());
  rclcpp::shutdown();
  return 0;
}
