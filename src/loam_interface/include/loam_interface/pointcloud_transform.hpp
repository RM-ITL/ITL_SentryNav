// Copyright 2026 ITL
// Licensed under the Apache License, Version 2.0.
#ifndef LOAM_INTERFACE__POINTCLOUD_TRANSFORM_HPP_
#define LOAM_INTERFACE__POINTCLOUD_TRANSFORM_HPP_

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <limits>
#include <string>

#include "sensor_msgs/msg/point_cloud2.hpp"
#include "tf2/LinearMath/Transform.h"

namespace loam_interface
{
namespace pointcloud_transform
{

inline uint32_t byteSwap32(uint32_t value)
{
  return ((value & 0x000000ffU) << 24) | ((value & 0x0000ff00U) << 8) |
         ((value & 0x00ff0000U) >> 8) | ((value & 0xff000000U) >> 24);
}

inline bool hostIsBigEndian()
{
  const uint16_t value = 0x0102;
  return reinterpret_cast<const uint8_t *>(&value)[0] == 0x01;
}

inline bool readFloat32(const uint8_t * data, bool data_is_bigendian, float & value)
{
  uint32_t bits;
  std::memcpy(&bits, data, sizeof(bits));
  if (hostIsBigEndian() != data_is_bigendian) {
    bits = byteSwap32(bits);
  }
  std::memcpy(&value, &bits, sizeof(value));
  return std::isfinite(value);
}

inline void writeFloat32(uint8_t * data, bool data_is_bigendian, float value)
{
  uint32_t bits;
  std::memcpy(&bits, &value, sizeof(bits));
  if (hostIsBigEndian() != data_is_bigendian) {
    bits = byteSwap32(bits);
  }
  std::memcpy(data, &bits, sizeof(bits));
}

inline bool transformPointCloudPreservingFields(
  const sensor_msgs::msg::PointCloud2 & input, const std::string & target_frame,
  const tf2::Transform & transform, sensor_msgs::msg::PointCloud2 & output)
{
  const uint64_t required_row_bytes = static_cast<uint64_t>(input.width) * input.point_step;
  const uint64_t required_data_bytes = static_cast<uint64_t>(input.height) * input.row_step;
  if (
    input.point_step < sizeof(float) || input.height == 0 || input.row_step < required_row_bytes ||
    required_data_bytes > input.data.size() || input.data.size() != required_data_bytes) {
    return false;
  }

  std::array<uint32_t, 3> offsets{};
  std::array<bool, 3> found{false, false, false};
  const char * names[] = {"x", "y", "z"};
  for (const auto & field : input.fields) {
    for (size_t i = 0; i < 3; ++i) {
      if (field.name != names[i]) {
        continue;
      }
      if (
        found[i] || field.datatype != sensor_msgs::msg::PointField::FLOAT32 || field.count != 1 ||
        field.offset > input.point_step - sizeof(float)) {
        return false;
      }
      offsets[i] = field.offset;
      found[i] = true;
    }
  }
  if (!std::all_of(found.begin(), found.end(), [](bool present) { return present; })) {
    return false;
  }

  output = input;
  output.header.frame_id = target_frame;
  for (uint32_t row = 0; row < input.height; ++row) {
    for (uint32_t column = 0; column < input.width; ++column) {
      const size_t point_offset =
        static_cast<size_t>(row) * input.row_step + static_cast<size_t>(column) * input.point_step;
      const uint8_t * source = input.data.data() + point_offset;
      float x, y, z;
      if (
        !readFloat32(source + offsets[0], input.is_bigendian, x) ||
        !readFloat32(source + offsets[1], input.is_bigendian, y) ||
        !readFloat32(source + offsets[2], input.is_bigendian, z)) {
        return false;
      }
      const tf2::Vector3 transformed = transform * tf2::Vector3(x, y, z);
      if (
        !std::isfinite(transformed.x()) || !std::isfinite(transformed.y()) ||
        !std::isfinite(transformed.z())) {
        return false;
      }
      uint8_t * destination = output.data.data() + point_offset;
      writeFloat32(
        destination + offsets[0], input.is_bigendian, static_cast<float>(transformed.x()));
      writeFloat32(
        destination + offsets[1], input.is_bigendian, static_cast<float>(transformed.y()));
      writeFloat32(
        destination + offsets[2], input.is_bigendian, static_cast<float>(transformed.z()));
    }
  }
  return true;
}

}  // namespace pointcloud_transform
}  // namespace loam_interface

#endif  // LOAM_INTERFACE__POINTCLOUD_TRANSFORM_HPP_
