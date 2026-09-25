// Copyright 2026 ITL
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

// 计划 task-2026-09-14-near-cloud-software.md §3 A1 / §7：
// 共享过期语义与字段编码的单元验收。

#include <gtest/gtest.h>

#include <cstdint>
#include <limits>
#include <vector>

#include "terrain_analysis/terrain_validity.hpp"

namespace
{

TEST(TerrainValidity, StampNsRoundTrip)
{
  const builtin_interfaces::msg::Time stamp = []() {
      builtin_interfaces::msg::Time t;
      t.sec = 1789277851;
      t.nanosec = 41423000U;
      return t;
    }();
  const int64_t ns = terrain_analysis::stampToNs(stamp);
  const builtin_interfaces::msg::Time back = terrain_analysis::nsToStamp(ns);
  EXPECT_EQ(back.sec, stamp.sec);
  EXPECT_EQ(back.nanosec, stamp.nanosec);
  EXPECT_EQ(ns, 1789277851LL * 1000000000LL + 41423000LL);
  // 负时间钳到 0：时间回退场景由调用方清缓存，不允许负戳进入编码。
  const builtin_interfaces::msg::Time clamped = terrain_analysis::nsToStamp(-5);
  EXPECT_EQ(clamped.sec, 0);
  EXPECT_EQ(clamped.nanosec, 0U);
}

TEST(TerrainValidity, CollapseKeepsEarliestSourceAndMeanGeometry)
{
  std::vector<terrain_analysis::TerrainMember> members;
  auto add = [&members](float x, float y, float z, int64_t t) {
      terrain_analysis::TerrainMember m;
      m.x = x;
      m.y = y;
      m.z = z;
      m.source_time_ns = t;
      members.push_back(m);
    };
  // 同一 0.05 m 网格内的两个成员：均值位置 + 最早来源时间。
  add(0.01f, 0.01f, 0.10f, 10000000000LL);
  add(0.02f, 0.02f, 0.12f, 9000000000LL);
  // 相邻网格的单独成员。
  add(0.30f, 0.30f, 0.05f, 9500000000LL);

  const std::vector<terrain_analysis::TerrainAggregate> aggregates =
    terrain_analysis::collapseToGrid(members, 0.05f);
  ASSERT_EQ(aggregates.size(), 2u);

  const terrain_analysis::TerrainAggregate * same_cell = nullptr;
  const terrain_analysis::TerrainAggregate * lone_cell = nullptr;
  for (const auto & aggregate : aggregates) {
    if (aggregate.member_count == 2) {
      same_cell = &aggregate;
    } else {
      lone_cell = &aggregate;
    }
  }
  ASSERT_NE(same_cell, nullptr);
  ASSERT_NE(lone_cell, nullptr);
  EXPECT_FLOAT_EQ(same_cell->x, 0.015f);
  EXPECT_FLOAT_EQ(same_cell->y, 0.015f);
  EXPECT_FLOAT_EQ(same_cell->z, 0.11f);
  // 聚合来源时间取成员最早值，不用均值伪造单点身份。
  EXPECT_EQ(same_cell->earliest_source_ns, 9000000000LL);
  EXPECT_EQ(lone_cell->earliest_source_ns, 9500000000LL);
  EXPECT_EQ(lone_cell->member_count, 1u);
}

TEST(TerrainValidity, CollapseRejectsInvalidLeafAndNonFinite)
{
  std::vector<terrain_analysis::TerrainMember> members;
  terrain_analysis::TerrainMember m;
  m.x = 1.0f;
  m.y = 1.0f;
  m.z = 1.0f;
  m.source_time_ns = 1;
  members.push_back(m);
  EXPECT_TRUE(terrain_analysis::collapseToGrid(members, 0.0f).empty());
  EXPECT_TRUE(terrain_analysis::collapseToGrid({}, 0.05f).empty());

  std::vector<terrain_analysis::TerrainMember> bad;
  bad.push_back([]() {
      terrain_analysis::TerrainMember m;
      m.x = std::numeric_limits<float>::quiet_NaN();
      m.y = 0.0f;
      m.z = 0.0f;
      m.source_time_ns = 1;
      return m;
    }());
  EXPECT_TRUE(terrain_analysis::collapseToGrid(bad, 0.05f).empty());
}

TEST(TerrainValidity, HashCollisionDoesNotMergeDistinctVoxels)
{
  const std::vector<terrain_analysis::TerrainMember> members{
    {-0.5f, 1.5f, 0.0f, 10, {}, {}}, {1.5f, -0.5f, 0.0f, 20, {}, {}}};
  const auto samples = terrain_analysis::collapseToGrid(members, 1.0f);
  ASSERT_EQ(samples.size(), 2u);
  EXPECT_EQ(samples[0].member_count, 1u);
  EXPECT_EQ(samples[1].member_count, 1u);
}

TEST(TerrainValidity, ReaggregationPreservesNewMemberAfterOldMemberExpires)
{
  std::vector<terrain_analysis::TerrainMember> members{
    {0.01f, 0.01f, 0.01f, 10, {}, {}}, {0.04f, 0.01f, 0.01f, 20, {}, {}}};
  const auto initial = terrain_analysis::geometrySamples(members, 0.05f, 100);
  ASSERT_EQ(initial.size(), 1u);
  ASSERT_EQ(members.size(), 2u);
  EXPECT_FLOAT_EQ(initial[0].x, 0.04f);
  EXPECT_EQ(initial[0].source_time_ns, 20);
  members.erase(members.begin());
  const auto refreshed = terrain_analysis::geometrySamples(members, 0.05f, 100);
  ASSERT_EQ(refreshed.size(), 1u);
  EXPECT_FLOAT_EQ(refreshed[0].x, 0.04f);
  EXPECT_EQ(refreshed[0].source_time_ns, 20);
}

TEST(TerrainValidity, GeometryKeepsEarliestProducerDeadlineOfActualSelectedMembers)
{
  sentry_interfaces::PointSource origin;
  origin.frame_ns = 100;
  origin.index = 1;
  std::vector<terrain_analysis::TerrainMember> members{
    {0.01f, 0.01f, 0.01f, 101, origin, 200},
    {0.02f, 0.01f, 0.01f, 102, origin, 180}};
  members[1].origin.index = 2;
  origin.frame_ns = 90;
  members.push_back({0.03f, 0.01f, 0.01f, 91, origin, 150});
  auto samples = terrain_analysis::geometrySamples(members, 0.05f, 500);
  ASSERT_EQ(samples.size(), 1u);
  EXPECT_FLOAT_EQ(samples[0].x, 0.015f);
  EXPECT_EQ(samples[0].source_time_ns, 101);
  EXPECT_EQ(samples[0].expiry_ns, 180);
  EXPECT_EQ(terrain_analysis::memberExpiry(samples[0], 500), 180);
  EXPECT_EQ(samples[0].origin.index, sentry_interfaces::no_point_identity);

  origin.frame_ns = 110;
  members.push_back({0.04f, 0.01f, 0.01f, 111, origin, 250});
  samples = terrain_analysis::geometrySamples(members, 0.05f, 500);
  ASSERT_EQ(samples.size(), 1u);
  EXPECT_EQ(samples[0].expiry_ns, 250);

  const std::vector<terrain_analysis::TerrainMember> legacy{
    {0.01f, 0.01f, 0.01f, 101, {}, terrain_analysis::kInvalidTimeNs}};
  EXPECT_EQ(terrain_analysis::geometrySamples(legacy, 0.05f, 500)[0].expiry_ns, 601);
}

TEST(TerrainValidity, EarlierValidTimeTreatsInvalidAsSentinelAndOnlyTightens)
{
  using terrain_analysis::earlierValidTime;
  using terrain_analysis::kInvalidTimeNs;
  EXPECT_EQ(earlierValidTime(kInvalidTimeNs, 120), 120);
  EXPECT_EQ(earlierValidTime(100, 120), 100);
  EXPECT_EQ(earlierValidTime(120, 100), 100);
  EXPECT_EQ(earlierValidTime(100, kInvalidTimeNs), 100);
}

TEST(TerrainValidity, OutputCloudCarriesExpiryFields)
{
  std::vector<terrain_analysis::OutputPoint> points;
  terrain_analysis::OutputPoint point;
  point.x = 1.5f;
  point.y = -2.5f;
  point.z = 0.3f;
  point.intensity = 0.12f;
  point.source_time_ns = 1789277851LL * 1000000000LL + 500000000LL;
  points.push_back(point);

  sensor_msgs::msg::PointCloud2 cloud;
  terrain_analysis::buildOutputCloud(points, "odom", terrain_analysis::nsToStamp(1), cloud);

  ASSERT_EQ(cloud.fields.size(), 6u);
  EXPECT_EQ(cloud.point_step, 24u);
  ASSERT_EQ(cloud.width, 1u);
  EXPECT_EQ(cloud.header.frame_id, "odom");
  EXPECT_TRUE(terrain_analysis::cloudHasTimeFields(cloud));

  std::vector<terrain_analysis::OutputPoint> parsed;
  ASSERT_TRUE(terrain_analysis::parseTimedCloud(cloud, parsed));
  ASSERT_EQ(parsed.size(), 1u);
  EXPECT_FLOAT_EQ(parsed[0].x, 1.5f);
  EXPECT_FLOAT_EQ(parsed[0].y, -2.5f);
  EXPECT_FLOAT_EQ(parsed[0].z, 0.3f);
  EXPECT_FLOAT_EQ(parsed[0].intensity, 0.12f);
  EXPECT_EQ(parsed[0].source_time_ns, point.source_time_ns);
}

TEST(TerrainValidity, ParseRejectsCloudWithoutTimeFields)
{
  // 旧版输出（只有 x/y/z/intensity）必须被明确拒绝，不能静默退回只看帧戳。
  std::vector<terrain_analysis::OutputPoint> points;
  terrain_analysis::OutputPoint point;
  point.x = 1.0f;
  point.source_time_ns = 5;
  points.push_back(point);
  sensor_msgs::msg::PointCloud2 cloud;
  terrain_analysis::buildOutputCloud(points, "odom", terrain_analysis::nsToStamp(1), cloud);
  cloud.fields.resize(4);  // 去掉 t_sec/t_nsec
  cloud.point_step = 16;
  cloud.row_step = cloud.point_step * cloud.width;
  cloud.data.resize(cloud.row_step);

  std::vector<terrain_analysis::OutputPoint> parsed;
  EXPECT_FALSE(terrain_analysis::parseTimedCloud(cloud, parsed));
  EXPECT_TRUE(parsed.empty());
  EXPECT_FALSE(terrain_analysis::cloudHasTimeFields(cloud));
}

TEST(TerrainValidity, TimedProvenanceCloudRetainsIdentityAndExpiry)
{
  terrain_analysis::OutputPoint point;
  point.x = 1.5f;
  point.y = -2.5f;
  point.z = 0.3f;
  point.intensity = 0.12f;
  point.source_time_ns = 1789277851LL * 1000000000LL + 500000000LL;
  point.origin.measurement_ns = 1789277850LL * 1000000000LL + 700000000LL;
  point.origin.frame_ns = 1789277850LL * 1000000000LL;
  point.origin.index = 37U;
  point.origin.generation = 4U;
  point.origin.interval_ns = 1789277850LL * 1000000000LL + 100000000LL;

  std_msgs::msg::Header header;
  header.frame_id = "odom";
  header.stamp = terrain_analysis::nsToStamp(point.origin.interval_ns);
  const auto cloud = [&]() {
      std::vector<sentry_interfaces::ProvenancePoint> points;
      points.push_back({point.x, point.y, point.z, point.intensity, point.origin,
        point.source_time_ns});
      return sentry_interfaces::provenanceCloud(points, header);
    }();

  std::vector<terrain_analysis::OutputPoint> parsed;
  ASSERT_TRUE(terrain_analysis::parseTimedCloud(cloud, parsed));
  ASSERT_EQ(parsed.size(), 1U);
  EXPECT_EQ(parsed[0].source_time_ns, point.source_time_ns);
  EXPECT_EQ(parsed[0].origin.measurement_ns, point.origin.measurement_ns);
  EXPECT_EQ(parsed[0].origin.frame_ns, point.origin.frame_ns);
  EXPECT_EQ(parsed[0].origin.index, point.origin.index);
  EXPECT_EQ(parsed[0].origin.generation, point.origin.generation);
  EXPECT_EQ(parsed[0].origin.interval_ns, point.origin.interval_ns);
}

TEST(TerrainValidity, ParseRejectsInvalidTimedCloudLayout)
{
  terrain_analysis::OutputPoint point;
  point.x = 1.0f;
  point.source_time_ns = 5000000000LL;
  sensor_msgs::msg::PointCloud2 cloud;
  terrain_analysis::buildOutputCloud({point}, "odom", terrain_analysis::nsToStamp(1), cloud);
  cloud.point_step = 20;
  cloud.row_step = cloud.point_step * cloud.width;
  cloud.data.resize(cloud.row_step);

  std::vector<terrain_analysis::OutputPoint> parsed;
  EXPECT_FALSE(terrain_analysis::parseTimedCloud(cloud, parsed));
  EXPECT_TRUE(parsed.empty());
}

TEST(TerrainValidity, GroundEstimateValidityRequiresSupportAndFinite)
{
  EXPECT_TRUE(terrain_analysis::groundEstimateValid(10, 10, 0.05f));
  EXPECT_FALSE(terrain_analysis::groundEstimateValid(9, 10, 0.05f));
  EXPECT_FALSE(
    terrain_analysis::groundEstimateValid(
      10, 10, std::numeric_limits<float>::quiet_NaN()));
  EXPECT_FALSE(
    terrain_analysis::groundEstimateValid(
      10, 10, std::numeric_limits<float>::infinity()));
}

}  // namespace
