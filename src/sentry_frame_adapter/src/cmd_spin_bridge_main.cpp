#include <memory>

#include "rclcpp/rclcpp.hpp"
#include "sentry_frame_adapter/cmd_spin_bridge_node.hpp"

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<sentry_frame_adapter::CmdSpinBridgeNode>());
  rclcpp::shutdown();
  return 0;
}
