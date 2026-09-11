#include <gtest/gtest.h>
#include <array>
#include <cstring>
#include <limits>
#include "sentry_sensor_pipeline/mid360_message_contract.hpp"

using namespace sentry_sensor_pipeline;
namespace
{
constexpr int64_t NOW = 2000000000LL;
Mid360InputContract config;

livox_ros_driver2::msg::CustomMsg custom()
{
  livox_ros_driver2::msg::CustomMsg msg;
  msg.header.frame_id = "mid360_frame";
  msg.header.stamp.sec = 1;
  msg.header.stamp.nanosec = 900000000;
  msg.timebase = 1900000000;
  msg.point_num = 2;
  msg.points.resize(2);
  msg.points[0].x = 1.0F;
  msg.points[1].x = 2.0F;
  msg.points[1].offset_time = 100000000;
  return msg;
}

sensor_msgs::msg::PointCloud2 cloud()
{
  sensor_msgs::msg::PointCloud2 msg;
  msg.header = custom().header;
  msg.width = 2;
  msg.height = 1;
  msg.point_step = 20;
  msg.row_step = 40;
  msg.data.resize(40);
  for (uint32_t i = 0; i < 4; ++i) {
    sensor_msgs::msg::PointField f;
    f.name = std::array<const char *, 4>{"x", "y", "z", "timestamp"}[i];
    f.offset = i * 4;
    f.count = 1;
    f.datatype = i == 3 ? 8 : 7;
    msg.fields.push_back(f);
  }
  double first = 1900000000.0, last = 2000000000.0;
  std::memcpy(msg.data.data() + 12, &first, 8);
  std::memcpy(msg.data.data() + 32, &last, 8);
  return msg;
}
}

TEST(Mid360InputContract, ValidRealFormatPreservesMeasurementTimes)
{
  const auto check = validateMid360Custom(custom(), NOW, config);
  ASSERT_TRUE(check.valid()) << check.error;
  EXPECT_EQ(check.stamp_ns, 1900000000);
  EXPECT_EQ(check.end_ns, NOW);
  const auto pc = validateMid360Cloud(cloud(), NOW, config);
  ASSERT_TRUE(pc.valid()) << pc.error;
  EXPECT_EQ(pc.end_ns, NOW);
}

TEST(Mid360InputContract, RejectsCustomStructuralAndNumericFailures)
{
  auto msg = custom();
  msg.point_num = 0;
  EXPECT_FALSE(validateMid360Custom(msg, NOW, config).valid());
  msg = custom(); msg.points.clear();
  EXPECT_FALSE(validateMid360Custom(msg, NOW, config).valid());
  msg = custom(); msg.timebase = 0;
  EXPECT_FALSE(validateMid360Custom(msg, NOW, config).valid());
  msg = custom(); msg.header.frame_id = "base_link";
  EXPECT_FALSE(validateMid360Custom(msg, NOW, config).valid());
  msg = custom(); msg.points[0].offset_time = 1;
  EXPECT_FALSE(validateMid360Custom(msg, NOW, config).valid());
  msg = custom(); msg.points[1].offset_time = 0;
  EXPECT_FALSE(validateMid360Custom(msg, NOW, config).valid());
  msg = custom(); msg.points[1].offset_time = 200000001;
  EXPECT_FALSE(validateMid360Custom(msg, NOW, config).valid());
  msg = custom(); msg.points[1].z = std::numeric_limits<float>::quiet_NaN();
  EXPECT_FALSE(validateMid360Custom(msg, NOW, config).valid());
  msg = custom(); msg.points.push_back(msg.points[0]); msg.point_num = 3;
  EXPECT_TRUE(validateMid360Custom(msg, NOW, config).valid());
}

TEST(Mid360InputContract, AcceptsUnsortedRealPointTimesWithoutRewritingData)
{
  auto msg = custom();
  std::reverse(msg.points.begin(), msg.points.end());
  const auto original = msg;
  auto checked = validateMid360Custom(msg, NOW, config);
  ASSERT_TRUE(checked.valid()) << checked.error;
  EXPECT_EQ(checked.end_ns, NOW);
  EXPECT_EQ(msg, original);
  auto pc = cloud();
  for (size_t i = 0; i < pc.point_step; ++i) {std::swap(pc.data[i], pc.data[i+pc.point_step]);}
  EXPECT_TRUE(validateMid360Cloud(pc, NOW, config).valid());
}

TEST(Mid360InputContract, RejectsPointCloudLayoutAndTimes)
{
  auto msg = cloud(); msg.width = 0;
  EXPECT_FALSE(validateMid360Cloud(msg, NOW, config).valid());
  msg = cloud(); msg.row_step = 39;
  EXPECT_FALSE(validateMid360Cloud(msg, NOW, config).valid());
  msg = cloud(); msg.fields[1].offset = 0;
  EXPECT_FALSE(validateMid360Cloud(msg, NOW, config).valid());
  msg = cloud(); msg.fields[0].count = 5;
  EXPECT_FALSE(validateMid360Cloud(msg, NOW, config).valid());
  msg = cloud(); msg.fields[0].datatype = 0;
  EXPECT_FALSE(validateMid360Cloud(msg, NOW, config).valid());
  msg = cloud(); msg.fields[0].name = "z";
  EXPECT_FALSE(validateMid360Cloud(msg, NOW, config).valid());
  msg = cloud(); double bad = std::numeric_limits<double>::infinity();
  std::memcpy(msg.data.data()+12, &bad, 8);
  EXPECT_FALSE(validateMid360Cloud(msg, NOW, config).valid());
  msg = cloud(); float nan = std::numeric_limits<float>::quiet_NaN();
  std::memcpy(msg.data.data(), &nan, 4);
  EXPECT_FALSE(validateMid360Cloud(msg, NOW, config).valid());
}

TEST(Mid360InputContract, RejectsOldFutureAndZeroTimes)
{
  EXPECT_FALSE(validateMid360Custom(custom(), NOW + 1000000000, config).valid());
  EXPECT_FALSE(validateMid360Custom(custom(), NOW - 1000000000, config).valid());
  auto msg = custom(); msg.header.stamp.sec = 0; msg.header.stamp.nanosec = 0;
  EXPECT_FALSE(validateMid360Custom(msg, NOW, config).valid());
  msg = custom(); msg.header.stamp.nanosec = 1000000000;
  EXPECT_FALSE(validateMid360Custom(msg, NOW, config).valid());
}

TEST(Mid360InputContract, ImuNormalizationOnlyChangesFrame)
{
  sensor_msgs::msg::Imu msg;
  msg.header = custom().header;
  msg.header.frame_id = "livox_frame";
  msg.linear_acceleration.z = 1.0;
  msg.angular_velocity.x = 0.02;
  msg.linear_acceleration_covariance[0] = 0.1;
  ASSERT_TRUE(validateMid360Imu(msg, NOW, config).valid());
  auto expected = msg;
  expected.header.frame_id = "mid360_imu_frame";
  EXPECT_EQ(normalizeMid360ImuFrame(msg, "mid360_imu_frame"), expected);
  msg.angular_velocity.y = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(validateMid360Imu(msg, NOW, config).valid());
}
