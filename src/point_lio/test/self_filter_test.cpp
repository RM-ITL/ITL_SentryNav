#include <gtest/gtest.h>
#include <limits>
#include <stdexcept>
#include "preprocess.h"

TEST(SelfFilter, InvalidEnabledConfigurationFails)
{
  Preprocess filter;
  const auto logger = rclcpp::get_logger("self_filter_test");
  EXPECT_THROW(filter.set_self_filter(true, {}, logger), std::invalid_argument);
  EXPECT_THROW(filter.set_self_filter(true, {0, 0, 0, 1, 1}, logger), std::invalid_argument);
  EXPECT_THROW(filter.set_self_filter(true, {1, 0, 0, -1, 1, 1}, logger), std::invalid_argument);
  EXPECT_THROW(filter.set_self_filter(true, {0, 0, 0, 1, 1,
    std::numeric_limits<double>::quiet_NaN()}, logger), std::invalid_argument);
  EXPECT_THROW(filter.set_self_filter(true, {0, 0, 0, 1, 1,
    std::numeric_limits<double>::infinity()}, logger), std::invalid_argument);
  EXPECT_NO_THROW(filter.set_self_filter(false, {}, logger));
}

TEST(SelfFilter, CustomMsgKeepsObstacleOutsideBoxAndPreservesPointTime)
{
  Preprocess filter;
  filter.set(false, AVIA, 0.01, 1);
  filter.N_SCANS = 4;
  auto message = std::make_shared<livox_ros_driver2::msg::CustomMsg>();
  for (size_t i = 0; i < 5; ++i) {
    livox_ros_driver2::msg::CustomPoint point;
    point.x = static_cast<float>(i + 1);
    point.offset_time = static_cast<uint32_t>(i * 1000000);
    point.reflectivity = 20;
    message->points.push_back(point);
  }
  message->point_num = message->points.size();
  PointCloudXYZI::Ptr original(new PointCloudXYZI);
  filter.process(message, original);
  ASSERT_EQ(original->size(), 4u);
  filter.set_self_filter(true, {1.5, -0.2, -0.2, 3.5, 0.2, 0.2}, rclcpp::get_logger("test"));
  PointCloudXYZI::Ptr output(new PointCloudXYZI);
  filter.process(message, output);
  ASSERT_EQ(output->size(), 2u);
  EXPECT_FLOAT_EQ(output->points[0].x, 4.0F);
  EXPECT_FLOAT_EQ(output->points[1].x, 5.0F);
  EXPECT_FLOAT_EQ(output->points[0].curvature, 3.0F);
  EXPECT_FLOAT_EQ(output->points[1].curvature, 4.0F);
  EXPECT_EQ(message->points.size(), 5u);
}
