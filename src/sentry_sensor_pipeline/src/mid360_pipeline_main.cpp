#include <memory>

#include "rclcpp/rclcpp.hpp"
#include "sentry_sensor_pipeline/mid360_pipeline_node.hpp"

int main(int argc, char ** argv)
{
  try {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<sentry_sensor_pipeline::Mid360PipelineNode>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
  } catch (const std::exception & error) {
    RCLCPP_ERROR(rclcpp::get_logger("mid360_pipeline"), "Mid360 节点失败：%s", error.what());
    if (rclcpp::ok()) {rclcpp::shutdown();}
    return 1;
  }
}
