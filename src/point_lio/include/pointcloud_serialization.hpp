// Copyright 2026 ITL
// Licensed under the Apache License, Version 2.0.
#ifndef POINT_LIO__POINTCLOUD_SERIALIZATION_HPP_
#define POINT_LIO__POINTCLOUD_SERIALIZATION_HPP_

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <limits>

#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/msg/point_field.hpp>

namespace point_lio
{
namespace serialization
{
inline std::size_t pointFieldElementSize(std::uint8_t datatype)
{
  using PointField = sensor_msgs::msg::PointField;
  switch (datatype) {
    case PointField::INT8:
    case PointField::UINT8:
      return 1;
    case PointField::INT16:
    case PointField::UINT16:
      return 2;
    case PointField::INT32:
    case PointField::UINT32:
    case PointField::FLOAT32:
      return 4;
    case PointField::FLOAT64:
      return 8;
    default:
      return 0;
  }
}

inline void zeroPointCloudTrailingPadding(sensor_msgs::msg::PointCloud2 & cloud)
{
  // pcl::toPCLPointCloud2 copies sizeof(PointT), including unregistered tail
  // storage such as PointXYZINormal::data_c[2..3]. Normalize only bytes after
  // the final declared PointField at the wire boundary. The PCL cloud and all
  // localization state remain untouched.
  const std::size_t point_step = cloud.point_step;
  const std::size_t row_step = cloud.row_step;
  if (point_step == 0 || cloud.fields.empty() ||
    cloud.width > std::numeric_limits<std::size_t>::max() / point_step)
  {
    return;
  }
  const std::size_t used_row_size = static_cast<std::size_t>(cloud.width) * point_step;
  if (row_step < used_row_size ||
    (row_step != 0 && cloud.height > std::numeric_limits<std::size_t>::max() / row_step))
  {
    return;
  }
  const std::size_t required_size = static_cast<std::size_t>(cloud.height) * row_step;
  if (cloud.data.size() < required_size) {return;}

  std::size_t declared_end = 0;
  for (const auto & field : cloud.fields) {
    const std::size_t element_size = pointFieldElementSize(field.datatype);
    const std::size_t offset = field.offset;
    if (element_size == 0 || offset > point_step ||
      field.count > (point_step - offset) / element_size)
    {
      return;
    }
    declared_end = std::max(
      declared_end, offset + static_cast<std::size_t>(field.count) * element_size);
  }
  if (declared_end >= point_step) {return;}

  for (std::size_t row = 0; row < cloud.height; ++row) {
    const std::size_t row_offset = row * row_step;
    for (std::size_t column = 0; column < cloud.width; ++column) {
      const std::size_t point_offset = row_offset + column * point_step;
      std::fill(
        cloud.data.begin() + point_offset + declared_end,
        cloud.data.begin() + point_offset + point_step, 0U);
    }
  }
}
}  // namespace serialization
}  // namespace point_lio

#endif  // POINT_LIO__POINTCLOUD_SERIALIZATION_HPP_
