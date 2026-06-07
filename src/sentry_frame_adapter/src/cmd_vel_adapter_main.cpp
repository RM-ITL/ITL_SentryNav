#include "sentry_frame_adapter/cmd_vel_adapter_node.hpp"

#include <memory>

#include "rclcpp/rclcpp.hpp"

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<sentry_frame_adapter::CmdVelAdapterNode>());
  rclcpp::shutdown();
  return 0;
}
