#include <memory>

#include "rclcpp/rclcpp.hpp"
#include "sentry_localization/pose_adapter_node.hpp"

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<sentry_localization::PoseAdapterNode>());
  rclcpp::shutdown();
  return 0;
}
