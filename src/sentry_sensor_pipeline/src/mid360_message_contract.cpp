#include "sentry_sensor_pipeline/mid360_message_contract.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstring>
#include <limits>
#include <map>
#include <vector>

namespace sentry_sensor_pipeline
{
namespace
{
MeasurementCheck headerCheck(const std_msgs::msg::Header & header, const std::string & frame)
{
  MeasurementCheck result;
  if (header.frame_id != frame) {
    result.error = "测量坐标系不符合输入契约";
  } else if (header.stamp.sec < 0 || header.stamp.nanosec >= 1000000000U) {
    result.error = "测量时间戳格式非法";
  } else {
    result.stamp_ns = static_cast<int64_t>(header.stamp.sec) * 1000000000LL +
      header.stamp.nanosec;
    result.end_ns = result.stamp_ns;
    if (result.stamp_ns <= 0) {
      result.error = "测量时间戳必须非零";
    }
  }
  return result;
}

MeasurementCheck ageCheck(MeasurementCheck result, int64_t now_ns, const Mid360InputContract & config)
{
  if (!result.valid()) {return result;}
  const double age = static_cast<double>(now_ns - result.end_ns) * 1e-9;
  if (now_ns <= 0 || age > config.max_age_s || age < -config.max_future_s) {
    result.error = "测量时间已过期、过度超前或 ROS 时钟尚未就绪";
  }
  return result;
}

template<typename T>
T readValue(const uint8_t * data, bool big_endian)
{
  std::array<uint8_t, sizeof(T)> bytes;
  std::copy_n(data, sizeof(T), bytes.begin());
  const uint16_t one = 1;
  const bool host_big_endian = *reinterpret_cast<const uint8_t *>(&one) == 0;
  if (host_big_endian != big_endian) {std::reverse(bytes.begin(), bytes.end());}
  T value;
  std::memcpy(&value, bytes.data(), sizeof(T));
  return value;
}

double numericField(const uint8_t * point, const sensor_msgs::msg::PointField & field, bool big_endian)
{
  return field.datatype == sensor_msgs::msg::PointField::FLOAT32 ?
    static_cast<double>(readValue<float>(point + field.offset, big_endian)) :
    readValue<double>(point + field.offset, big_endian);
}
}  // namespace

sensor_msgs::msg::Imu normalizeMid360ImuFrame(
  const sensor_msgs::msg::Imu & input, const std::string & imu_frame)
{
  auto output = input;
  output.header.frame_id = imu_frame;
  return output;
}

MeasurementCheck validateMid360Custom(
  const livox_ros_driver2::msg::CustomMsg & msg, int64_t now_ns, const Mid360InputContract & config)
{
  auto result = headerCheck(msg.header, config.cloud_frame);
  if (!result.valid()) {return result;}
  if (msg.point_num == 0 || msg.point_num != msg.points.size()) {
    result.error = "CustomMsg 点数为空或与容器不一致";
    return result;
  }
  if (msg.timebase != static_cast<uint64_t>(result.stamp_ns)) {
    result.error = "CustomMsg timebase 与 header 不一致";
    return result;
  }
  // Livox 实际组帧中的数组顺序不保证逐点时间递增；使用测量范围，不重排或修改输入。
  uint32_t first_offset = std::numeric_limits<uint32_t>::max();
  uint32_t last_offset = 0;
  for (const auto & point : msg.points) {
    if (!std::isfinite(point.x) || !std::isfinite(point.y) || !std::isfinite(point.z)) {
      result.error = "CustomMsg 坐标包含非有限数";
      return result;
    }
    if (point.offset_time * 1e-9 > config.max_scan_span_s) {
      result.error = "CustomMsg 逐点时间跨度超限";
      return result;
    }
    first_offset = std::min(first_offset, point.offset_time);
    last_offset = std::max(last_offset, point.offset_time);
  }
  if (first_offset != 0 || last_offset == 0) {
    result.error = "CustomMsg 首点偏移或帧跨度非法";
    return result;
  }
  result.end_ns += last_offset;
  return ageCheck(result, now_ns, config);
}

MeasurementCheck validateMid360Cloud(
  const sensor_msgs::msg::PointCloud2 & msg, int64_t now_ns, const Mid360InputContract & config)
{
  auto result = headerCheck(msg.header, config.cloud_frame);
  if (!result.valid()) {return result;}
  if (!msg.width || !msg.height || !msg.point_step ||
    static_cast<uint64_t>(msg.width) * msg.point_step > msg.row_step ||
    static_cast<uint64_t>(msg.row_step) * msg.height != msg.data.size())
  {
    result.error = "PointCloud2 为空或行列步长与数据长度不一致";
    return result;
  }
  std::map<std::string, sensor_msgs::msg::PointField> fields;
  std::vector<std::pair<uint64_t, uint64_t>> ranges;
  constexpr std::array<uint64_t, 9> sizes{0, 1, 1, 2, 2, 4, 4, 4, 8};
  for (const auto & field : msg.fields) {
    if (field.name.empty() || field.datatype == 0 || field.datatype >= sizes.size() ||
      field.count == 0 || !fields.emplace(field.name, field).second)
    {
      result.error = "PointCloud2 字段缺失、重复或类型非法";
      return result;
    }
    const uint64_t end = field.offset + sizes[field.datatype] * field.count;
    if (end > msg.point_step) {
      result.error = "PointCloud2 字段越过点步长";
      return result;
    }
    ranges.emplace_back(field.offset, end);
  }
  std::sort(ranges.begin(), ranges.end());
  for (size_t i = 1; i < ranges.size(); ++i) {
    if (ranges[i].first < ranges[i - 1].second) {
      result.error = "PointCloud2 字段重叠";
      return result;
    }
  }
  for (const auto & name : {"x", "y", "z"}) {
    const auto it = fields.find(name);
    if (it == fields.end() || it->second.count != 1 ||
      (it->second.datatype != 7 && it->second.datatype != 8))
    {
      result.error = "PointCloud2 缺少合法的 XYZ 浮点字段";
      return result;
    }
  }
  const auto timestamp = fields.find("timestamp");
  if (timestamp != fields.end() &&
    (timestamp->second.count != 1 || timestamp->second.datatype != 8))
  {
    result.error = "Livox PointCloud2 timestamp 必须为单个 FLOAT64 纳秒值";
    return result;
  }
  double first_time = std::numeric_limits<double>::infinity(), last_time = 0.0;
  for (size_t row = 0; row < msg.height; ++row) {
    for (size_t column = 0; column < msg.width; ++column) {
      const auto * point = msg.data.data() + row * msg.row_step + column * msg.point_step;
      for (const auto & name : {"x", "y", "z"}) {
        if (!std::isfinite(numericField(point, fields.at(name), msg.is_bigendian))) {
          result.error = "PointCloud2 XYZ 包含非有限数";
          return result;
        }
      }
      if (timestamp != fields.end()) {
        const double value = numericField(point, timestamp->second, msg.is_bigendian);
        if (!std::isfinite(value) || value <= 0 || value >= 9.22e18)
        {
          result.error = "PointCloud2 逐点时间非法";
          return result;
        }
        first_time = std::min(first_time, value);
        last_time = std::max(last_time, value);
      }
    }
  }
  if (timestamp != fields.end()) {
    // 驱动把 uint64 纳秒转换为 double，允许最多 1 us 的表示误差。
    const double span = (last_time - first_time) * 1e-9;
    if (std::abs(first_time - static_cast<double>(result.stamp_ns)) > 1000.0 ||
      span <= 0 || span > config.max_scan_span_s)
    {
      result.error = "PointCloud2 首点时间不匹配或帧跨度非法";
      return result;
    }
    result.end_ns = static_cast<int64_t>(last_time);
  }
  return ageCheck(result, now_ns, config);
}

MeasurementCheck validateMid360Imu(
  const sensor_msgs::msg::Imu & msg, int64_t now_ns, const Mid360InputContract & config)
{
  auto result = headerCheck(msg.header, config.imu_frame);
  for (double value : {msg.linear_acceleration.x, msg.linear_acceleration.y,
    msg.linear_acceleration.z, msg.angular_velocity.x, msg.angular_velocity.y, msg.angular_velocity.z})
  {
    if (!std::isfinite(value)) {result.error = "IMU 六轴包含非有限数";}
  }
  return ageCheck(result, now_ns, config);
}
}  // namespace sentry_sensor_pipeline
