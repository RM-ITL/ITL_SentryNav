#include "sentry_frame_adapter/safety_gate_node.hpp"

#include <memory>

#include "rclcpp/rclcpp.hpp"

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<sentry_frame_adapter::SafetyGateNode>());
  rclcpp::shutdown();
  return 0;
}
