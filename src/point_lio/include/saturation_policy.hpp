#pragma once

#include <array>
#include <cmath>
#include <cstddef>
#include <stdexcept>
#include <string>
#include <vector>

namespace point_lio
{

constexpr double kSaturationThresholdRatio = 0.99;

inline void validatePositiveFiniteParameter(
  const double value,
  const char * const parameter_name)
{
  if (!std::isfinite(value) || value <= 0.0) {
    throw std::invalid_argument(std::string(parameter_name) + " 必须是有限正数");
  }
}

inline void validateFixedSizeFiniteVectorParameter(
  const std::vector<double> & values,
  const std::size_t expected_size,
  const char * const parameter_name)
{
  const std::string requirement =
    std::string(parameter_name) + " 必须恰好包含 " +
    std::to_string(expected_size) + " 个有限数";
  if (values.size() != expected_size) {
    throw std::invalid_argument(
      requirement + "（实际 " + std::to_string(values.size()) + " 个）");
  }
  for (const double value : values) {
    if (!std::isfinite(value)) {
      throw std::invalid_argument(requirement);
    }
  }
}

// 模长必须有限且非零：零向量在下游会变成除零；逐元素 finite 又拦不住
// DBL_MAX 一类输入在 value*value 求和时溢出。std::hypot 用缩放算法避免中间
// 平方溢出，若数学模长本身超出 double 则返回 inf 并在这里 fail-fast。
inline void validateNonZeroVectorParameter(
  const std::vector<double> & values,
  const char * const parameter_name)
{
  double norm = 0.0;
  for (const double value : values) {
    norm = std::hypot(norm, value);
  }
  if (!(norm > 0.0) || !std::isfinite(norm)) {
    throw std::invalid_argument(
      std::string(parameter_name) + " 模长必须非零且有限（否则下游归一化无定义）");
  }
}

inline bool areImuMeasurementsFinite(
  const std::array<double, 3> & angular_velocity,
  const std::array<double, 3> & linear_acceleration)
{
  for (std::size_t axis = 0; axis < angular_velocity.size(); ++axis) {
    if (
      !std::isfinite(angular_velocity[axis]) ||
      !std::isfinite(linear_acceleration[axis])) {
      return false;
    }
  }
  return true;
}

// 空数组保持既有标量 satu_acc 语义；非空数组只供同输入回放诊断使用。
inline std::array<double, 3> resolveSatuAccAxis(
  const double satu_acc,
  const std::vector<double> & axis_override)
{
  validatePositiveFiniteParameter(satu_acc, "mapping.satu_acc");

  if (axis_override.empty()) {
    return {satu_acc, satu_acc, satu_acc};
  }

  if (axis_override.size() != 3U) {
    throw std::invalid_argument("逐轴 satu_acc 覆盖必须恰好包含三个值");
  }

  std::array<double, 3> thresholds{};
  for (std::size_t index = 0; index < thresholds.size(); ++index) {
    if (!std::isfinite(axis_override[index]) || axis_override[index] <= 0.0) {
      throw std::invalid_argument("逐轴 satu_acc 覆盖必须全部为有限正数");
    }
    thresholds[index] = axis_override[index];
  }
  return thresholds;
}

// check_saturation 只控制有限测量的幅值门；NaN/Inf 永远不能进入 Kalman 更新。
inline bool shouldRejectImuMeasurement(
  const double measurement,
  const double threshold,
  const bool check_saturation)
{
  if (!std::isfinite(measurement)) {
    return true;
  }
  return check_saturation &&
         std::fabs(measurement) >= kSaturationThresholdRatio * threshold;
}

}  // namespace point_lio
