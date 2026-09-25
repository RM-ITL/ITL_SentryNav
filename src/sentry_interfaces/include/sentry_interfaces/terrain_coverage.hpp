// Copyright 2026 ITL
// Licensed under the Apache License, Version 2.0.
#ifndef SENTRY_INTERFACES__TERRAIN_COVERAGE_HPP_
#define SENTRY_INTERFACES__TERRAIN_COVERAGE_HPP_
#include <cmath>
#include <vector>
#include "sentry_interfaces/msg/terrain_cloud_status.hpp"

namespace sentry_interfaces
{
inline bool validUnknownBounds(const std::vector<float> & bounds)
{
  if (bounds.empty() || bounds.size() % 4 || bounds.size() > 4 * 16384) {return false;}
  for (size_t i = 0; i < bounds.size(); i += 4) {
    for (size_t j = 0; j < 4; ++j) {
      if (!std::isfinite(bounds[i+j]) || std::abs(bounds[i+j]) > 100000.0F) {return false;}
    }
    const float dx = bounds[i+2] - bounds[i], dy = bounds[i+3] - bounds[i+1];
    if (!(dx > 0 && dx <= 2.0F && dy > 0 && dy <= 2.0F)) {return false;}
  }
  return true;
}

// Permission here is only for consumers that implement ALL rectangles. Legacy
// safety/map consumers continue requiring ground_valid and therefore stop.
inline bool terrainCoverageUsable(const msg::TerrainCloudStatus & status, bool allow_partial)
{
  if (!status.output_valid || status.degraded || status.header.frame_id != "odom" ||
    status.watermark != status.header.stamp) {return false;}
  if (status.ground_valid) {return !status.partial_output && status.unknown_bounds.empty();}
  return allow_partial && status.partial_output && validUnknownBounds(status.unknown_bounds);
}

inline void appendUnknownBounds(
  std::vector<float> & bounds, float centre_x, float centre_y, float size)
{
  // Pad representational/grid boundary roundoff conservatively.
  const float half = size * .5F + 1e-5F;
  bounds.insert(bounds.end(), {centre_x-half, centre_y-half, centre_x+half, centre_y+half});
}
}  // namespace sentry_interfaces
#endif
