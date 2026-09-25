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

// 计划 task-2026-09-14-near-cloud-software.md §3 A2 / §7：
// costmap 消费时逐点有效期判定的单元验收（整数截止边界与字段缺失拒绝）。

#include "pb_nav2_plugins/layers/point_expiry.hpp"

#include <gtest/gtest.h>

#include <cstdint>
#include <cstring>
#include <vector>

namespace
{

using sensor_msgs::msg::PointCloud2;
using sensor_msgs::msg::PointField;

// 构造带 t_sec/t_nsec 到期字段的观察云（与 terrain_analysis 输出布局一致）。
PointCloud2 makeCloud(const std::vector<int64_t> & expiry_ns)
{
  PointCloud2 cloud;
  const char * names[6] = {"x", "y", "z", "intensity", "t_sec", "t_nsec"};
  const uint8_t types[6] = {PointField::FLOAT32, PointField::FLOAT32, PointField::FLOAT32,
                            PointField::FLOAT32, PointField::INT32,   PointField::UINT32};
  for (size_t i = 0; i < 6; ++i) {
    PointField field;
    field.name = names[i];
    field.datatype = types[i];
    field.offset = static_cast<uint32_t>(i * 4);
    field.count = 1;
    cloud.fields.push_back(field);
  }
  cloud.height = 1;
  cloud.width = static_cast<uint32_t>(expiry_ns.size());
  cloud.is_dense = true;
  cloud.is_bigendian = false;
  cloud.point_step = 24;
  cloud.row_step = cloud.point_step * cloud.width;
  cloud.data.resize(cloud.row_step);
  for (size_t i = 0; i < expiry_ns.size(); ++i) {
    unsigned char * base = cloud.data.data() + i * cloud.point_step;
    float xyz[4] = {1.0f, 2.0f, 0.3f, 0.1f};
    std::memcpy(base, xyz, sizeof(xyz));
    const int64_t ns = expiry_ns[i];
    const int32_t sec = static_cast<int32_t>(ns / 1000000000LL);
    const uint32_t nsec = static_cast<uint32_t>(ns % 1000000000LL);
    std::memcpy(base + 16, &sec, sizeof(sec));
    std::memcpy(base + 20, &nsec, sizeof(nsec));
  }
  return cloud;
}

TEST(PointExpiry, DetectsExpiryFields)
{
  EXPECT_TRUE(pb_nav2_costmap_2d::cloudHasExpiryFields(makeCloud({100})));
  // 旧版 terrain 输出（只有 x/y/z/intensity）。
  PointCloud2 legacy = makeCloud({100});
  legacy.fields.resize(4);
  legacy.point_step = 16;
  legacy.row_step = legacy.point_step * legacy.width;
  legacy.data.resize(legacy.row_step);
  EXPECT_FALSE(pb_nav2_costmap_2d::cloudHasExpiryFields(legacy));
  // 字段名对但类型错（FLOAT32 绝对时间）必须拒绝。
  PointCloud2 wrong_type = makeCloud({100});
  wrong_type.fields[4].datatype = PointField::FLOAT32;
  EXPECT_FALSE(pb_nav2_costmap_2d::cloudHasExpiryFields(wrong_type));
}

TEST(PointExpiry, MixedFreshAndExpiredPoints)
{
  // 10.0 s 发布、10.1 s 到期的成员在 10.2 s 消费时必须拒绝（计划 §3 A3.3 反例）；
  // 10.3 s 到期的成员仍可标记。
  const int64_t t = 10LL * 1000000000LL;
  const auto cloud = makeCloud({t + 100000000LL, t + 300000000LL, t + 100000000LL});
  const auto scan = pb_nav2_costmap_2d::scanPointExpiry(cloud, t + 200000000LL, true);
  EXPECT_TRUE(scan.fields_usable);
  EXPECT_EQ(scan.total_points, 3u);
  EXPECT_EQ(scan.expired_points, 2u);
  EXPECT_EQ(scan.fresh_points, 1u);
}

TEST(PointExpiry, IntegerBoundaryAtExactExpiry)
{
  // consume_now == valid_until 的整数截止边界：到期（与发布侧 watermark < valid_until
  // 互补，发布与消费两侧都不含糊）。
  const int64_t t = 1000000000000LL;
  const auto cloud = makeCloud({t});
  EXPECT_EQ(pb_nav2_costmap_2d::scanPointExpiry(cloud, t - 1, true).fresh_points, 1u);
  EXPECT_EQ(pb_nav2_costmap_2d::scanPointExpiry(cloud, t, true).expired_points, 1u);
  EXPECT_EQ(pb_nav2_costmap_2d::scanPointExpiry(cloud, t + 1, true).expired_points, 1u);
}

TEST(PointExpiry, RequiredFieldsMissingRejectsWholeObservation)
{
  PointCloud2 legacy = makeCloud({100});
  legacy.fields.resize(4);
  legacy.point_step = 16;
  legacy.row_step = legacy.point_step * legacy.width;
  legacy.data.resize(legacy.row_step);

  const auto strict = pb_nav2_costmap_2d::scanPointExpiry(legacy, 1000, true);
  EXPECT_FALSE(strict.fields_usable) << "要求字段时缺失必须整条拒绝，不能退回只看帧戳";
  EXPECT_EQ(strict.total_points, 0u);

  // 未启用时不判定（legacy 行为由上层开关控制）。
  const auto lenient = pb_nav2_costmap_2d::scanPointExpiry(legacy, 1000, false);
  EXPECT_TRUE(lenient.fields_usable);
  EXPECT_EQ(lenient.total_points, 0u);
}

}  // namespace

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
