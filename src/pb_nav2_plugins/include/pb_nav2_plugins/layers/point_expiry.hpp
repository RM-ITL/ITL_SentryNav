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

// 计划 task-2026-09-14-near-cloud-software.md §3 A2（costmap 消费时有效期）：
// terrain 输出点携带 t_sec(INT32)/t_nsec(UINT32) = 有效期截止时刻。
// ObservationBuffer 的变换/裁剪按 point_step 整块拷贝，字段可保留到消费点；
// 本帮助函数在每轮标记前逐点重查 consume_now < valid_until。

#ifndef PB_NAV2_PLUGINS__LAYERS__POINT_EXPIRY_HPP_
#define PB_NAV2_PLUGINS__LAYERS__POINT_EXPIRY_HPP_

#include <cstdint>
#include <exception>

#include "sensor_msgs/msg/point_cloud2.hpp"
#include "sensor_msgs/point_cloud2_iterator.hpp"

namespace pb_nav2_costmap_2d
{

inline bool cloudHasExpiryFields(const sensor_msgs::msg::PointCloud2 & cloud)
{
  if (cloud.is_bigendian || cloud.point_step < 24 || cloud.height != 1 ||
    cloud.row_step != static_cast<uint64_t>(cloud.width) * cloud.point_step ||
    cloud.data.size() != cloud.row_step) {
    return false;
  }
  bool has_sec = false;
  bool has_nsec = false;
  for (const auto & field : cloud.fields) {
    if (field.name == "t_sec" && field.datatype == sensor_msgs::msg::PointField::INT32) {
      if (has_sec || field.count != 1 || field.offset > cloud.point_step - 4) {
        return false;
      }
      has_sec = true;
    }
    if (field.name == "t_nsec" && field.datatype == sensor_msgs::msg::PointField::UINT32) {
      if (has_nsec || field.count != 1 || field.offset > cloud.point_step - 4) {
        return false;
      }
      has_nsec = true;
    }
  }
  return has_sec && has_nsec;
}

// 逐点到期扫描结果。
struct ExpiryScan
{
  uint32_t total_points{0};
  uint32_t fresh_points{0};
  uint32_t expired_points{0};
  // require_fields 且字段缺失/布局非法时为 false：整条观察必须拒绝，
  // 不能静默退回只看帧戳。
  bool fields_usable{true};
};

// 统计一条观察云的逐点有效期。now_ns 为消费时刻（同域 ROS 时钟，int64 纳秒）；
// 点在 now_ns >= valid_until 时到期（与 terrain 发布侧 watermark < valid_until 对齐）。
inline ExpiryScan scanPointExpiry(
  const sensor_msgs::msg::PointCloud2 & cloud, int64_t now_ns, bool require_fields)
{
  ExpiryScan result;
  const bool has_fields = cloudHasExpiryFields(cloud);
  if (require_fields && !has_fields) {
    result.fields_usable = false;
    return result;
  }
  if (!has_fields) {
    // 未要求字段时按“无法判定”处理为新鲜（legacy 行为），由调用方决定是否启用。
    return result;
  }
  try {
    sensor_msgs::PointCloud2ConstIterator<int32_t> it_sec(cloud, "t_sec");
    sensor_msgs::PointCloud2ConstIterator<uint32_t> it_nsec(cloud, "t_nsec");
    for (; it_sec != it_sec.end(); ++it_sec, ++it_nsec) {
      result.total_points++;
      const int64_t expiry_ns =
        (static_cast<int64_t>(*it_sec) * 1000000000LL) + static_cast<int64_t>(*it_nsec);
      if (*it_sec < 0 || *it_nsec >= 1000000000U || now_ns >= expiry_ns) {
        result.expired_points++;
      } else {
        result.fresh_points++;
      }
    }
  } catch (const std::exception &) {
    result = ExpiryScan{};
    result.fields_usable = false;
  }
  return result;
}

}  // namespace pb_nav2_costmap_2d

#endif  // PB_NAV2_PLUGINS__LAYERS__POINT_EXPIRY_HPP_
