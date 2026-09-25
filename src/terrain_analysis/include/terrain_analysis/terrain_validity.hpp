// Copyright 2026 ITL SentryNav contributors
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
//
// A 批（task-2026-09-14-near-cloud-software.md §3 A1）公共来源记录/字段编码/过期
// 帮助函数。terrain_analysis 与 terrain_analysis_ext 共用，避免两份过期语义漂移。
//
// 语义边界（计划 §2.1）：
// - 进程内时间一律 int64 纳秒；PointCloud2 逐点时间使用 INT32 sec + UINT32 nanosec
//   字段，不使用 FLOAT32 绝对时间。
// - A 阶段的来源基准是注册输入帧（registered_scan header），不是原始每点采集时间。
// - 几何均值不携带伪造的单点身份：聚类的来源时间取成员最早值，到期即整体失效。

#ifndef TERRAIN_ANALYSIS__TERRAIN_VALIDITY_HPP_
#define TERRAIN_ANALYSIS__TERRAIN_VALIDITY_HPP_

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <limits>
#include <string>
#include <unordered_map>
#include <vector>

#include "builtin_interfaces/msg/time.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "sensor_msgs/point_cloud2_iterator.hpp"
#include "sentry_interfaces/point_provenance.hpp"

namespace terrain_analysis
{

// 进程内统一使用 int64 纳秒；无效/未知时间用 kInvalidTimeNs 表示。
constexpr int64_t kInvalidTimeNs = std::numeric_limits<int64_t>::min();

inline int64_t stampToNs(const builtin_interfaces::msg::Time & stamp)
{
  return (static_cast<int64_t>(stamp.sec) * 1000000000LL) + static_cast<int64_t>(stamp.nanosec);
}

inline builtin_interfaces::msg::Time nsToStamp(int64_t ns)
{
  builtin_interfaces::msg::Time stamp;
  if (ns < 0) {
    stamp.sec = 0;
    stamp.nanosec = 0;
    return stamp;
  }
  stamp.sec = static_cast<int32_t>(ns / 1000000000LL);
  stamp.nanosec = static_cast<uint32_t>(ns % 1000000000LL);
  return stamp;
}

// terrain 体素缓存成员：坐标 + 注册来源时间（纳秒）。
// 不用 PCL 点类型：VoxelGrid 会对额外字段求均值，伪造单点时间。
struct TerrainMember
{
  float x = 0.0f;
  float y = 0.0f;
  float z = 0.0f;
  int64_t source_time_ns = kInvalidTimeNs;
  sentry_interfaces::PointSource origin;
  // Optional producer-owned deadline.  Legacy registered inputs derive it from
  // source_time_ns + decay; independent obstacle inputs retain their exact TTL.
  int64_t expiry_ns = kInvalidTimeNs;
};

inline int64_t memberExpiry(const TerrainMember & member, int64_t decay_ns)
{
  if (member.expiry_ns != kInvalidTimeNs) {
    return member.expiry_ns;
  }
  if (member.source_time_ns == kInvalidTimeNs) {
    return kInvalidTimeNs;
  }
  return member.source_time_ns + decay_ns;
}

// 聚类（0.05/0.1 m 网格均值）结果：几何均值保留既有语义，来源时间取成员最早值。
// 计划 §2.1：聚合有效期由实际参与成员决定，A 采用成员截止时间的最早值。
struct TerrainAggregate
{
  float x = 0.0f;
  float y = 0.0f;
  float z = 0.0f;
  int64_t earliest_source_ns = kInvalidTimeNs;
  uint32_t member_count = 0;
  int64_t selected_frame_ns = 0;
  sentry_interfaces::PointSource origin;
  int64_t earliest_expiry_ns = kInvalidTimeNs;
};

// 从仍然有效的原始成员生成独立几何采样，绝不覆盖输入成员缓存。每个网格输出：
// - 位置 = 成员均值（既有几何语义，隔离寿命效应）
// - earliest_source_ns = 成员最早来源时间（不伪造单点身份）
inline std::vector<TerrainAggregate> collapseToGrid(
  const std::vector<TerrainMember> & members, float leaf_size, bool newest_frame_only = false,
  int64_t decay_ns = 0)
{
  std::vector<TerrainAggregate> aggregates;
  if (!std::isfinite(leaf_size) || !(leaf_size > 0.0f) || members.empty()) {
    return aggregates;
  }
  struct KeyHash
  {
    size_t operator()(const std::array<int, 3> & key) const
    {
      return static_cast<size_t>(key[0]) * 73856093ULL ^
             static_cast<size_t>(key[1]) * 19349669ULL ^
             static_cast<size_t>(key[2]) * 83492791ULL;
    }
  };
  // A hash collision is not spatial equality (notably mirrored negative cells).
  std::unordered_map<std::array<int, 3>, size_t, KeyHash> cell_index;
  aggregates.reserve(members.size());
  for (const TerrainMember & member : members) {
    if (!std::isfinite(member.x) || !std::isfinite(member.y) || !std::isfinite(member.z)) {
      continue;
    }
    const int cell_x = static_cast<int>(std::floor(member.x / leaf_size));
    const int cell_y = static_cast<int>(std::floor(member.y / leaf_size));
    const int cell_z = static_cast<int>(std::floor(member.z / leaf_size));
    const std::array<int, 3> key{cell_x, cell_y, cell_z};
    const int64_t frame_ns = member.origin.frame_ns > 0 ?
      member.origin.frame_ns : member.source_time_ns;
    auto found = cell_index.find(key);
    if (found == cell_index.end()) {
      TerrainAggregate aggregate;
      aggregate.x = member.x;
      aggregate.y = member.y;
      aggregate.z = member.z;
      aggregate.earliest_source_ns = member.source_time_ns;
      aggregate.member_count = 1;
      aggregate.selected_frame_ns = frame_ns;
      aggregate.origin = member.origin;
      aggregate.earliest_expiry_ns = memberExpiry(member, decay_ns);
      aggregates.push_back(aggregate);
      cell_index.emplace(key, aggregates.size() - 1);
    } else {
      TerrainAggregate & aggregate = aggregates[found->second];
      if (newest_frame_only && frame_ns < aggregate.selected_frame_ns) {
        continue;
      }
      if (newest_frame_only && frame_ns > aggregate.selected_frame_ns) {
        aggregate.x = member.x;
        aggregate.y = member.y;
        aggregate.z = member.z;
        aggregate.earliest_source_ns = member.source_time_ns;
        aggregate.member_count = 1;
        aggregate.selected_frame_ns = frame_ns;
        aggregate.origin = member.origin;
        aggregate.earliest_expiry_ns = memberExpiry(member, decay_ns);
        continue;
      }
      const uint32_t count = aggregate.member_count;
      aggregate.x = (aggregate.x * static_cast<float>(count) + member.x) /
        static_cast<float>(count + 1);
      aggregate.y = (aggregate.y * static_cast<float>(count) + member.y) /
        static_cast<float>(count + 1);
      aggregate.z = (aggregate.z * static_cast<float>(count) + member.z) /
        static_cast<float>(count + 1);
      aggregate.member_count = count + 1;
      aggregate.origin.index = sentry_interfaces::no_point_identity;
      if (member.source_time_ns < aggregate.earliest_source_ns) {
        aggregate.earliest_source_ns = member.source_time_ns;
      }
      aggregate.origin.measurement_ns = aggregate.earliest_source_ns;
      aggregate.earliest_expiry_ns = std::min(
        aggregate.earliest_expiry_ns, memberExpiry(member, decay_ns));
    }
  }
  return aggregates;
}

inline std::vector<TerrainMember> geometrySamples(
  const std::vector<TerrainMember> & members, float leaf_size, int64_t decay_ns)
{
  std::vector<TerrainMember> samples;
  // Use only real members of the newest observed frame in each spatial cell.
  // Mixing historical frames into every new mean would keep its deadline at
  // the oldest frame even when current observations fully cover the cell.
  const auto aggregates = collapseToGrid(members, leaf_size, true, decay_ns);
  samples.reserve(aggregates.size());
  for (const auto & aggregate : aggregates) {
    samples.push_back({aggregate.x, aggregate.y, aggregate.z, aggregate.earliest_source_ns,
      aggregate.origin, aggregate.earliest_expiry_ns});
  }
  return samples;
}

// 输出点云字段布局：x/y/z/intensity + t_sec(INT32) + t_nsec(UINT32)，point_step=24。
// intensity 在输出阶段表示离地高度；t_* 是该输出证据的注册来源时间。
constexpr const char * kTimeSecField = "t_sec";
constexpr const char * kTimeNsecField = "t_nsec";

struct OutputPoint
{
  float x = 0.0f;
  float y = 0.0f;
  float z = 0.0f;
  float intensity = 0.0f;
  int64_t source_time_ns = kInvalidTimeNs;
  // source_time_ns is the historical API name for the output expiry (t_*).
  // Actual measurement identity/time is carried separately, never averaged.
  sentry_interfaces::PointSource origin;
};

// Tighten an existing evidence deadline without letting the sentinel minimum
// swallow every real positive timestamp.  Callers may retain an earlier ground
// deadline and then add geometry/support deadlines conservatively.
inline int64_t earlierValidTime(int64_t current, int64_t candidate)
{
  if (candidate == kInvalidTimeNs) {return current;}
  if (current == kInvalidTimeNs || candidate < current) {return candidate;}
  return current;
}

inline bool cloudHasTimeFields(const sensor_msgs::msg::PointCloud2 & cloud)
{
  bool has_sec = false;
  bool has_nsec = false;
  for (const auto & field : cloud.fields) {
    if (field.name == kTimeSecField && field.datatype == sensor_msgs::msg::PointField::INT32) {
      has_sec = true;
    }
    if (field.name == kTimeNsecField && field.datatype == sensor_msgs::msg::PointField::UINT32) {
      has_nsec = true;
    }
  }
  return has_sec && has_nsec;
}

// 显式构造带时间字段的输出云。不能用 pcl::toROSMsg(PointXYZI)：会丢额外字段。
inline void buildOutputCloud(
  const std::vector<OutputPoint> & points, const std::string & frame_id,
  const builtin_interfaces::msg::Time & stamp, sensor_msgs::msg::PointCloud2 & cloud)
{
  if (std::any_of(points.begin(), points.end(), [](const OutputPoint & p) {
      return p.origin.frame_ns > 0;
    })) {
    std::vector<sentry_interfaces::ProvenancePoint> output;
    output.reserve(points.size());
    for (const auto & point : points) {
      output.push_back({point.x, point.y, point.z, point.intensity, point.origin, point.source_time_ns});
    }
    std_msgs::msg::Header header;
    header.frame_id = frame_id;
    header.stamp = stamp;
    cloud = sentry_interfaces::provenanceCloud(output, header);
    return;
  }
  cloud.fields.clear();
  auto add_field = [&cloud](const char * name, uint8_t type, uint32_t offset) {
      sensor_msgs::msg::PointField field;
      field.name = name;
      field.datatype = type;
      field.offset = offset;
      field.count = 1;
      cloud.fields.push_back(field);
    };
  add_field("x", sensor_msgs::msg::PointField::FLOAT32, 0);
  add_field("y", sensor_msgs::msg::PointField::FLOAT32, 4);
  add_field("z", sensor_msgs::msg::PointField::FLOAT32, 8);
  add_field("intensity", sensor_msgs::msg::PointField::FLOAT32, 12);
  add_field(kTimeSecField, sensor_msgs::msg::PointField::INT32, 16);
  add_field(kTimeNsecField, sensor_msgs::msg::PointField::UINT32, 20);

  cloud.header.stamp = stamp;
  cloud.header.frame_id = frame_id;
  cloud.height = 1;
  cloud.width = static_cast<uint32_t>(points.size());
  cloud.is_bigendian = false;
  cloud.is_dense = true;
  cloud.point_step = 24;
  cloud.row_step = cloud.point_step * cloud.width;
  cloud.data.resize(cloud.row_step);
  unsigned char * data = cloud.data.data();
  for (size_t i = 0; i < points.size(); ++i) {
    const OutputPoint & point = points[i];
    unsigned char * base = data + i * cloud.point_step;
    float xyz_intensity[4] = {point.x, point.y, point.z, point.intensity};
    std::memcpy(base, xyz_intensity, sizeof(xyz_intensity));
    int64_t ns = point.source_time_ns;
    if (ns < 0) {
      ns = 0;
    }
    const int32_t sec = static_cast<int32_t>(ns / 1000000000LL);
    const uint32_t nsec = static_cast<uint32_t>(ns % 1000000000LL);
    std::memcpy(base + 16, &sec, sizeof(sec));
    std::memcpy(base + 20, &nsec, sizeof(nsec));
  }
}

// 从带时间字段的云中显式解析成员（ext 合并近场用）。
// pcl::fromROSMsg 会丢 t_* 字段，因此这里必须显式解析。
// 返回 false 表示字段缺失/布局非法——调用方必须明确拒绝，不能静默退回只看帧戳。
inline bool parseTimedCloud(
  const sensor_msgs::msg::PointCloud2 & cloud, std::vector<OutputPoint> & points)
{
  points.clear();
  if (!cloudHasTimeFields(cloud) || cloud.is_bigendian || cloud.height == 0 ||
    cloud.point_step < 24 ||
    cloud.row_step != static_cast<uint64_t>(cloud.width) * cloud.point_step ||
    cloud.data.size() != cloud.row_step * cloud.height) {
    return false;
  }
  const auto valid_field = [&cloud](
    const char * name, uint8_t datatype) {
      const auto found = std::count_if(cloud.fields.begin(), cloud.fields.end(),
        [name](const sensor_msgs::msg::PointField & field) {
          return field.name == name;
        });
      if (found != 1) {return false;}
      const auto field = std::find_if(cloud.fields.begin(), cloud.fields.end(),
        [name](const sensor_msgs::msg::PointField & candidate) {
          return candidate.name == name;
        });
      return field->datatype == datatype && field->count == 1 &&
             field->offset <= cloud.point_step - 4;
    };
  if (!valid_field("x", sensor_msgs::msg::PointField::FLOAT32) ||
    !valid_field("y", sensor_msgs::msg::PointField::FLOAT32) ||
    !valid_field("z", sensor_msgs::msg::PointField::FLOAT32) ||
    !valid_field("intensity", sensor_msgs::msg::PointField::FLOAT32) ||
    !valid_field(kTimeSecField, sensor_msgs::msg::PointField::INT32) ||
    !valid_field(kTimeNsecField, sensor_msgs::msg::PointField::UINT32)) {
    return false;
  }
  try {
    sensor_msgs::PointCloud2ConstIterator<float> it_x(cloud, "x");
    sensor_msgs::PointCloud2ConstIterator<float> it_y(cloud, "y");
    sensor_msgs::PointCloud2ConstIterator<float> it_z(cloud, "z");
    sensor_msgs::PointCloud2ConstIterator<float> it_i(cloud, "intensity");
    sensor_msgs::PointCloud2ConstIterator<int32_t> it_sec(cloud, kTimeSecField);
    sensor_msgs::PointCloud2ConstIterator<uint32_t> it_nsec(cloud, kTimeNsecField);
    for (; it_x != it_x.end(); ++it_x, ++it_y, ++it_z, ++it_i, ++it_sec, ++it_nsec) {
      OutputPoint point;
      point.x = *it_x;
      point.y = *it_y;
      point.z = *it_z;
      point.intensity = *it_i;
      if (*it_sec < 0 || *it_nsec >= 1000000000U || !std::isfinite(point.x) ||
        !std::isfinite(point.y) || !std::isfinite(point.z) ||
        !std::isfinite(point.intensity)) {
        points.clear();
        return false;
      }
      point.source_time_ns =
        (static_cast<int64_t>(*it_sec) * 1000000000LL) + static_cast<int64_t>(*it_nsec);
      // t_sec/t_nsec encode the expiry deadline, not the measurement source.
      // OutputPoint::source_time_ns is the existing API slot for that deadline.
      points.push_back(point);
    }
  } catch (const std::exception &) {
    points.clear();
    return false;
  }
  const bool has_provenance = std::any_of(cloud.fields.begin(), cloud.fields.end(),
    [](const sensor_msgs::msg::PointField & field) {return field.name == "m_sec";});
  if (has_provenance) {
    std::vector<sentry_interfaces::ProvenancePoint> originals;
    if (!sentry_interfaces::parseProvenanceCloud(cloud, originals) || originals.size() != points.size()) {
      points.clear();
      return false;
    }
    for (size_t i = 0; i < points.size(); ++i) {
      // parseProvenanceCloud intentionally owns identity fields; retain the
      // independently parsed TTL because it is the consumer-side deadline.
      points[i].origin = originals[i].source;
    }
  }
  return true;
}

// 地面基准有效性（计划 §3 A1.7）：支持数、有限性与来源时间共同决定。
// 数量足够不是充分条件——调用方还须保证样本未过期（过期删除在估计前完成）。
inline bool groundEstimateValid(int support_count, int min_block_point_num, float elevation)
{
  return support_count >= min_block_point_num && std::isfinite(elevation);
}

}  // namespace terrain_analysis

#endif  // TERRAIN_ANALYSIS__TERRAIN_VALIDITY_HPP_
