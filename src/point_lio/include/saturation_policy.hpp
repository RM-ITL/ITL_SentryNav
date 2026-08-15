#pragma once

#include <array>
#include <cmath>
#include <stdexcept>
#include <vector>

namespace point_lio
{

constexpr double kSaturationThresholdRatio = 0.99;

// 空数组保持既有标量 satu_acc 语义；非空数组只供同输入回放诊断使用。
inline std::array<double, 3> resolveSatuAccAxis(
  const double satu_acc,
  const std::vector<double> & axis_override)
{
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

inline bool isAccelerationSaturated(const double acceleration, const double threshold)
{
  return std::fabs(acceleration) >= kSaturationThresholdRatio * threshold;
}

}  // namespace point_lio
