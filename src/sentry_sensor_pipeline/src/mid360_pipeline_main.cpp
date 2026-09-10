#include <memory>

#include "rclcpp/rclcpp.hpp"
#include "sentry_sensor_pipeline/mid360_pipeline_node.hpp"

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<sentry_sensor_pipeline::Mid360PipelineNode>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
