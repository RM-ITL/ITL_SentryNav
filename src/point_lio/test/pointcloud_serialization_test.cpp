// Copyright 2026 ITL
// Licensed under the Apache License, Version 2.0.
#include <gtest/gtest.h>

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <vector>

#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/msg/point_field.hpp>

#include "pointcloud_serialization.hpp"

namespace
{
sensor_msgs::msg::PointField field(
  const char * name, std::uint32_t offset, std::uint8_t datatype,
  std::uint32_t count = 1)
{
  sensor_msgs::msg::PointField result;
  result.name = name;
  result.offset = offset;
  result.datatype = datatype;
  result.count = count;
  return result;
}
}  // namespace

TEST(PointCloudSerialization, ZeroesOnlyTrailingUndeclaredBytesForEveryPoint)
{
  using sensor_msgs::msg::PointField;
  sensor_msgs::msg::PointCloud2 cloud;
  cloud.height = 2;
  cloud.width = 2;
  cloud.point_step = 48;
  cloud.row_step = 104;  // Two points plus eight bytes of row padding.
  cloud.fields = {
    field("x", 0, PointField::FLOAT32),
    field("y", 4, PointField::FLOAT32),
    field("z", 8, PointField::FLOAT32),
    field("normal_x", 16, PointField::FLOAT32),
    field("normal_y", 20, PointField::FLOAT32),
    field("normal_z", 24, PointField::FLOAT32),
    field("intensity", 32, PointField::FLOAT32),
    field("curvature", 36, PointField::FLOAT32),
  };
  cloud.data.resize(cloud.height * cloud.row_step);
  for (std::size_t i = 0; i < cloud.data.size(); ++i) {
    cloud.data[i] = static_cast<std::uint8_t>((i % 251) + 1);
  }
  const auto before = cloud.data;

  point_lio::serialization::zeroPointCloudTrailingPadding(cloud);

  for (std::size_t row = 0; row < cloud.height; ++row) {
    const std::size_t row_offset = row * cloud.row_step;
    for (std::size_t column = 0; column < cloud.width; ++column) {
      const std::size_t point_offset = row_offset + column * cloud.point_step;
      for (std::size_t offset = 0; offset < 40; ++offset) {
        EXPECT_EQ(cloud.data[point_offset + offset], before[point_offset + offset]);
      }
      for (std::size_t offset = 40; offset < cloud.point_step; ++offset) {
        EXPECT_EQ(cloud.data[point_offset + offset], 0U);
      }
    }
    for (std::size_t offset = cloud.width * cloud.point_step; offset < cloud.row_step; ++offset) {
      EXPECT_EQ(cloud.data[row_offset + offset], before[row_offset + offset]);
    }
  }
}

TEST(PointCloudSerialization, MalformedMetadataLeavesPayloadUntouched)
{
  using sensor_msgs::msg::PointField;
  sensor_msgs::msg::PointCloud2 cloud;
  cloud.height = 1;
  cloud.width = 1;
  cloud.point_step = 16;
  cloud.row_step = 16;
  cloud.fields = {field("bad", 15, PointField::FLOAT32)};
  cloud.data.assign(16, 0xA5);
  const auto before = cloud.data;

  point_lio::serialization::zeroPointCloudTrailingPadding(cloud);

  EXPECT_EQ(cloud.data, before);
}
