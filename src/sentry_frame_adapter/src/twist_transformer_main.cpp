#include "sentry_frame_adapter/twist_transformer_node.hpp"

#include "rclcpp/rclcpp.hpp"

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<sentry_frame_adapter::TwistTransformerNode>());
  rclcpp::shutdown();
  return 0;
}
