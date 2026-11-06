#include <gtest/gtest.h>

#include <chrono>
#include <string>

#include "bounded_path.hpp"

namespace
{
using point_lio::BoundedPath;
using namespace std::chrono_literals;

geometry_msgs::msg::PoseStamped pose(int stamp, const std::string & frame = "camera_init")
{
  geometry_msgs::msg::PoseStamped sample;
  sample.header.stamp.sec = stamp;
  sample.header.frame_id = frame;
  sample.pose.position.x = stamp;
  sample.pose.orientation.w = 1.;
  return sample;
}

TEST(BoundedPath, RetainsOnlyRecentSamplesAndMeasurementHeaders)
{
  BoundedPath history(3, 1ms);
  nav_msgs::msg::Path output;
  for (int i = 1; i <= 6; ++i) {
    ASSERT_TRUE(history.update(pose(i), BoundedPath::Clock::time_point{} + i * 1ms, output));
    ASSERT_LE(output.poses.size(), 3U);
  }
  ASSERT_EQ(history.size(), 3U);
  ASSERT_EQ(output.poses.size(), 3U);
  EXPECT_EQ(output.poses[0].header.stamp.sec, 4);
  EXPECT_EQ(output.poses[1].header.stamp.sec, 5);
  EXPECT_EQ(output.poses[2].header.stamp.sec, 6);
  EXPECT_EQ(output.header, output.poses.back().header);
  EXPECT_DOUBLE_EQ(output.poses.back().pose.position.x, 6.);
}

TEST(BoundedPath, LongSequenceBoundsMemoryAndFullPathPublicationRate)
{
  BoundedPath history;
  nav_msgs::msg::Path output;
  int publications = 0;
  for (int i = 0; i <= 20000; ++i) {
    if (history.update(pose(i), BoundedPath::Clock::time_point{} + i * 1ms, output)) {
      ++publications;
      EXPECT_LE(output.poses.size(), BoundedPath::kMaxPoses);
    }
    ASSERT_LE(history.size(), BoundedPath::kMaxPoses);
  }
  EXPECT_EQ(publications, 101);  // Immediate first sample, then at most every 200 ms.
  EXPECT_EQ(history.size(), BoundedPath::kMaxPoses);
  ASSERT_EQ(output.poses.size(), BoundedPath::kMaxPoses);
  EXPECT_EQ(output.poses.front().header.stamp.sec, 19001);
  EXPECT_EQ(output.poses.back().header.stamp.sec, 20000);
}

TEST(BoundedPath, MeasurementClockCannotBypassSteadyRateLimit)
{
  BoundedPath history;
  nav_msgs::msg::Path output;
  const auto start = BoundedPath::Clock::time_point{};
  ASSERT_TRUE(history.update(pose(10), start, output));
  EXPECT_FALSE(history.update(pose(100000), start + 199ms, output));
  EXPECT_TRUE(history.update(pose(100001), start + 200ms, output));
  EXPECT_EQ(output.header.stamp.sec, 100001);
}

TEST(BoundedPath, DuplicateMeasurementReplacesLastSample)
{
  BoundedPath history;
  nav_msgs::msg::Path output;
  const auto start = BoundedPath::Clock::time_point{};
  ASSERT_TRUE(history.update(pose(10), start, output));
  auto changed = pose(10);
  changed.pose.position.x = 42.;
  ASSERT_TRUE(history.update(changed, start + 200ms, output));
  ASSERT_EQ(output.poses.size(), 1U);
  EXPECT_DOUBLE_EQ(output.poses.back().pose.position.x, 42.);
}

TEST(BoundedPath, MeasurementRewindClearsHistoryButNotSteadyDeadline)
{
  BoundedPath history;
  nav_msgs::msg::Path output;
  const auto start = BoundedPath::Clock::time_point{};
  ASSERT_TRUE(history.update(pose(10), start, output));
  ASSERT_TRUE(history.update(pose(11), start + 200ms, output));
  ASSERT_FALSE(history.update(pose(3), start + 201ms, output));
  EXPECT_EQ(history.size(), 1U);
  ASSERT_TRUE(history.update(pose(4), start + 400ms, output));
  ASSERT_EQ(output.poses.size(), 2U);
  EXPECT_EQ(output.poses.front().header.stamp.sec, 3);
  EXPECT_EQ(output.header.stamp.sec, 4);
}

TEST(BoundedPath, FrameChangeDoesNotJoinUnrelatedTrajectories)
{
  BoundedPath history;
  nav_msgs::msg::Path output;
  const auto start = BoundedPath::Clock::time_point{};
  ASSERT_TRUE(history.update(pose(10), start, output));
  ASSERT_TRUE(history.update(pose(11, "other"), start + 200ms, output));
  ASSERT_EQ(output.poses.size(), 1U);
  EXPECT_EQ(output.header.frame_id, "other");
}

TEST(BoundedPath, InvalidHeadersDoNotEnterHistory)
{
  BoundedPath history;
  nav_msgs::msg::Path output;
  const auto start = BoundedPath::Clock::time_point{};
  EXPECT_FALSE(history.update(pose(-1), start, output));
  EXPECT_FALSE(history.update(pose(1, ""), start, output));
  auto invalid = pose(1);
  invalid.header.stamp.nanosec = 1000000000U;
  EXPECT_FALSE(history.update(invalid, start, output));
  EXPECT_EQ(history.size(), 0U);
  EXPECT_TRUE(history.update(pose(1), start, output));
}

TEST(BoundedPath, InvalidCapacityOrRateCannotDisableBounds)
{
  EXPECT_THROW(BoundedPath(0), std::invalid_argument);
  EXPECT_THROW(BoundedPath(10, 0ms), std::invalid_argument);
  EXPECT_THROW(BoundedPath(10, -1ms), std::invalid_argument);
}
}  // namespace
