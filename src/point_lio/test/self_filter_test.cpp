#include <gtest/gtest.h>
#include <cmath>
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

TEST(SelfFilter, InvalidCylinderConfigurationFailsAndDisabledGeometryIsIgnored)
{
  Preprocess filter;
  const auto logger = rclcpp::get_logger("test");
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const double inf = std::numeric_limits<double>::infinity();
  for (const std::vector<double> values : {
    std::vector<double>{0, 0, 1, 0}, {0, 0, 0, 0, 1}, {0, 0, -1, 0, 1},
    {0, 0, 1, 1, 0}, {0, 0, 1, 1, 1}, {nan, 0, 1, 0, 1}, {0, 0, inf, 0, 1}}) {
    EXPECT_THROW(filter.set_self_filter(true, {}, values, logger), std::invalid_argument);
    EXPECT_FALSE(filter.self_filter_enable);
  }
  EXPECT_THROW(filter.set_self_filter(true, {}, {}, logger), std::invalid_argument);
  EXPECT_NO_THROW(filter.set_self_filter(false, {}, {nan}, logger));
  EXPECT_NO_THROW(filter.set_self_filter(true, {}, {0, 0, .361, .310, .520}, logger));
}

namespace
{
auto make_self_filter_cloud()
{
  auto msg = std::make_shared<livox_ros_driver2::msg::CustomMsg>();
  msg->header.stamp.sec = 12;
  return msg;
}

void append_point(
  const livox_ros_driver2::msg::CustomMsg::SharedPtr & msg, float x, float y, float z)
{
  livox_ros_driver2::msg::CustomPoint point;
  point.x = x;
  point.y = y;
  point.z = z;
  point.reflectivity = static_cast<uint8_t>(msg->points.size());
  point.offset_time = static_cast<uint32_t>(msg->points.size() * 1000000);
  msg->points.push_back(point);
  msg->point_num = msg->points.size();
}
}  // namespace

TEST(SelfFilter, ChassisCylinderRejectsAllYawAnglesKeepsOutsideReturnsAndCutFrameTimes)
{
  auto msg = make_self_filter_cloud();
  append_point(msg, 2, 0, 0);  // Historical CustomMsg processing skips point zero.
  append_point(msg, 3, 0, 0);  // Historical cutting skips the first retained point.
  std::vector<size_t> expected{1};
  for (int step = 0; step < 12; ++step) {
    const double yaw = step * 2 * std::acos(-1) / 12;
    // Both points pass the existing 0.5 m spherical blind gate.
    append_point(msg, .33 * std::cos(yaw), .33 * std::sin(yaw), .42);
    expected.push_back(msg->points.size());
    append_point(msg, .38 * std::cos(yaw), .38 * std::sin(yaw), .42);
  }
  // The recorded normal-tag false returns remain outside the chassis envelope.
  expected.push_back(msg->points.size());
  append_point(msg, .247, .320, .417);
  expected.push_back(msg->points.size());
  append_point(msg, .284, .315, .427);
  const auto original = *msg;
  Preprocess filter;
  filter.set(false, AVIA, .5, 1);
  filter.N_SCANS = 4;
  filter.set_mid360_tag_filter("strict");
  filter.set_self_filter(true, {}, {0, 0, .361, .310, .520}, rclcpp::get_logger("test"));
  PointCloudXYZI::Ptr result(new PointCloudXYZI);
  filter.process(msg, result);
  ASSERT_EQ(result->size(), expected.size());
  for (size_t i = 0; i < expected.size(); ++i) {
    const auto & raw = msg->points[expected[i]];
    EXPECT_FLOAT_EQ(result->points[i].x, raw.x);
    EXPECT_FLOAT_EQ(result->points[i].y, raw.y);
    EXPECT_FLOAT_EQ(result->points[i].z, raw.z);
    EXPECT_FLOAT_EQ(result->points[i].intensity, raw.reflectivity);
    EXPECT_FLOAT_EQ(result->points[i].curvature, raw.offset_time / 1e6);
  }
  std::deque<PointCloudXYZI::Ptr> cuts;
  std::deque<double> starts;
  filter.process_cut_frame_livox(msg, cuts, starts, 2, 10);
  ASSERT_EQ(cuts.size(), 2U);
  ASSERT_EQ(starts.size(), cuts.size());
  size_t cursor = 1;
  for (size_t c = 0; c < cuts.size(); ++c) {
    for (const auto & point : cuts[c]->points) {
      ASSERT_LT(cursor, expected.size());
      const auto & raw = msg->points[expected[cursor++]];
      EXPECT_FLOAT_EQ(point.x, raw.x);
      EXPECT_FLOAT_EQ(point.intensity, raw.reflectivity);
      EXPECT_NEAR(starts[c] + point.curvature, 12000.0 + raw.offset_time / 1e6, 1e-5);
    }
  }
  EXPECT_EQ(cursor, expected.size());
  EXPECT_EQ(*msg, original);
  filter.set_self_filter(false, {}, {}, rclcpp::get_logger("test"));
  filter.process(msg, result);
  EXPECT_EQ(result->size(), msg->points.size() - 1);
}

TEST(SelfFilter, FiniteCylindersRespectHeightBoundariesAndUnionWithBoxes)
{
  auto msg = make_self_filter_cloud();
  append_point(msg, 3, 0, 0);
  append_point(msg, .5, 0, .5);  // Radial and lower boundary: rejected.
  append_point(msg, 0, .5, 1);  // Upper boundary: rejected.
  append_point(msg, 0, .25, .49);  // Above the finite cylinder: retained.
  append_point(msg, 0, .25, 1.01);  // Below it: retained.
  append_point(msg, 2, 0, .75);  // Second cylinder, offset from origin: rejected.
  append_point(msg, -2, 0, .75);  // Box: rejected.
  append_point(msg, .51, 0, .75);  // Just outside radius: retained.
  Preprocess filter;
  filter.set(false, AVIA, .01, 1);
  filter.N_SCANS = 4;
  filter.set_self_filter(true, {-2.1, -.1, .5, -1.9, .1, 1},
    {0, 0, .5, .5, 1, 2, 0, .2, .5, 1}, rclcpp::get_logger("test"));
  PointCloudXYZI::Ptr result(new PointCloudXYZI);
  filter.process(msg, result);
  ASSERT_EQ(result->size(), 3U);
  EXPECT_FLOAT_EQ(result->points[0].intensity, 3);
  EXPECT_FLOAT_EQ(result->points[1].intensity, 4);
  EXPECT_FLOAT_EQ(result->points[2].intensity, 7);
}

TEST(SelfFilter, GeometryAfterStrideDoesNotReselectPointsAndFullyRejectedScanIsEmpty)
{
  auto msg = make_self_filter_cloud();
  for (int i = 0; i < 7; ++i) {
    append_point(msg, i == 2 ? .3 : .7, 0, .40 + i * .01);
  }
  Preprocess filter;
  filter.set(false, AVIA, .01, 2);
  filter.N_SCANS = 4;
  filter.set_self_filter(true, {}, {0, 0, .361, .310, .520}, rclcpp::get_logger("test"));
  PointCloudXYZI::Ptr result(new PointCloudXYZI);
  filter.process(msg, result);
  ASSERT_EQ(result->size(), 2U);
  EXPECT_FLOAT_EQ(result->points[0].intensity, 4);
  EXPECT_FLOAT_EQ(result->points[1].intensity, 6);
  for (auto & point : msg->points) {point.x = .3;}
  filter.process(msg, result);
  EXPECT_TRUE(result->empty());
  std::deque<PointCloudXYZI::Ptr> cuts;
  std::deque<double> starts;
  filter.process_cut_frame_livox(msg, cuts, starts, 2, 10);
  EXPECT_TRUE(cuts.empty());
  EXPECT_TRUE(starts.empty());
}
