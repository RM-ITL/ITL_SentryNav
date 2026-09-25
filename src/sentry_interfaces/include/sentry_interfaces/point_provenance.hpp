// Copyright 2026 ITL
// Licensed under the Apache License, Version 2.0.
#ifndef SENTRY_INTERFACES__POINT_PROVENANCE_HPP_
#define SENTRY_INTERFACES__POINT_PROVENANCE_HPP_

#include <array>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <limits>
#include <vector>

#include "sensor_msgs/msg/point_cloud2.hpp"
#include "std_msgs/msg/header.hpp"

namespace sentry_interfaces
{
constexpr uint32_t no_point_identity = std::numeric_limits<uint32_t>::max();

struct PointSource
{
  int64_t measurement_ns{0};
  int64_t frame_ns{0};
  uint32_t index{no_point_identity};
  uint32_t generation{0};
  int64_t interval_ns{0};
};

struct ProvenancePoint
{
  float x{0}, y{0}, z{0}, intensity{0};
  PointSource source;
  int64_t expiry_ns{0};
};

inline builtin_interfaces::msg::Time provenanceStamp(int64_t ns)
{
  builtin_interfaces::msg::Time result;
  if (ns > 0) {
    result.sec = static_cast<int32_t>(ns / 1000000000LL);
    result.nanosec = static_cast<uint32_t>(ns % 1000000000LL);
  }
  return result;
}

inline sensor_msgs::msg::PointCloud2 provenanceCloud(
  const std::vector<ProvenancePoint> & points, const std_msgs::msg::Header & header)
{
  using Field = sensor_msgs::msg::PointField;
  sensor_msgs::msg::PointCloud2 cloud;
  cloud.header = header;
  cloud.height = 1;
  cloud.width = points.size();
  cloud.point_step = 56;
  cloud.row_step = cloud.point_step * cloud.width;
  cloud.is_dense = true;
  const char * names[] = {"x", "y", "z", "intensity", "m_sec", "m_nsec", "frame_sec",
    "frame_nsec", "point_index", "source_generation", "interval_sec", "interval_nsec", "t_sec", "t_nsec"};
  for (uint32_t i = 0; i < 14; ++i) {
    Field field;
    field.name = names[i];
    field.offset = 4 * i;
    field.count = 1;
    field.datatype = i < 4 ? Field::FLOAT32 :
      ((i == 4 || i == 6 || i == 10 || i == 12) ? Field::INT32 : Field::UINT32);
    cloud.fields.push_back(field);
  }
  cloud.data.resize(cloud.row_step);
  for (size_t i = 0; i < points.size(); ++i) {
    const auto & point = points[i];
    auto * data = cloud.data.data() + i * cloud.point_step;
    const float xyz[] = {point.x, point.y, point.z, point.intensity};
    std::memcpy(data, xyz, sizeof(xyz));
    const auto write_time = [&](size_t offset, int64_t ns) {
        const auto stamp = provenanceStamp(ns);
        std::memcpy(data + offset, &stamp.sec, 4);
        std::memcpy(data + offset + 4, &stamp.nanosec, 4);
      };
    write_time(16, point.source.measurement_ns);
    write_time(24, point.source.frame_ns);
    std::memcpy(data + 32, &point.source.index, 4);
    std::memcpy(data + 36, &point.source.generation, 4);
    write_time(40, point.source.interval_ns);
    write_time(48, point.expiry_ns);
  }
  return cloud;
}

inline bool parseProvenanceCloud(
  const sensor_msgs::msg::PointCloud2 & cloud, std::vector<ProvenancePoint> & points)
{
  using Field = sensor_msgs::msg::PointField;
  points.clear();
  const char * names[] = {"x", "y", "z", "intensity", "m_sec", "m_nsec", "frame_sec",
    "frame_nsec", "point_index", "source_generation", "interval_sec", "interval_nsec"};
  if (cloud.is_bigendian || cloud.height != 1 || cloud.point_step < 48 ||
    cloud.row_step != static_cast<uint64_t>(cloud.width) * cloud.point_step ||
    cloud.data.size() != cloud.row_step) {return false;}
  std::array<uint32_t, 12> offsets{};
  for (size_t i = 0; i < offsets.size(); ++i) {
    bool found = false;
    for (const auto & field : cloud.fields) {
      if (field.name != names[i]) {continue;}
      const auto type = i < 4 ? Field::FLOAT32 :
        ((i == 4 || i == 6 || i == 10) ? Field::INT32 : Field::UINT32);
      if (found || field.datatype != type || field.count != 1 ||
        field.offset > cloud.point_step - 4) {return false;}
      offsets[i] = field.offset;
      found = true;
    }
    if (!found) {return false;}
  }
  points.reserve(cloud.width);
  for (size_t i = 0; i < cloud.width; ++i) {
    const auto * data = cloud.data.data() + i * cloud.point_step;
    ProvenancePoint point;
    float * geometry[] = {&point.x, &point.y, &point.z, &point.intensity};
    for (size_t j = 0; j < 4; ++j) {
      std::memcpy(geometry[j], data + offsets[j], 4);
      if (!std::isfinite(*geometry[j])) {points.clear(); return false;}
    }
    const auto read_time = [&](size_t field, int64_t & ns) {
        int32_t sec;
        uint32_t nsec;
        std::memcpy(&sec, data + offsets[field], 4);
        std::memcpy(&nsec, data + offsets[field + 1], 4);
        if (sec < 0 || nsec >= 1000000000U) {return false;}
        ns = static_cast<int64_t>(sec) * 1000000000LL + nsec;
        return true;
      };
    if (!read_time(4, point.source.measurement_ns) || !read_time(6, point.source.frame_ns) ||
      !read_time(10, point.source.interval_ns)) {points.clear(); return false;}
    std::memcpy(&point.source.index, data + offsets[8], 4);
    std::memcpy(&point.source.generation, data + offsets[9], 4);
    points.push_back(point);
  }
  return true;
}
}  // namespace sentry_interfaces
#endif
