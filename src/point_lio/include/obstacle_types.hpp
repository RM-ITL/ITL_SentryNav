// Copyright 2026 ITL
// Licensed under the Apache License, Version 2.0.
#ifndef POINT_LIO__OBSTACLE_TYPES_HPP_
#define POINT_LIO__OBSTACLE_TYPES_HPP_
#include <string>
#include <vector>
#include "sentry_interfaces/point_provenance.hpp"
namespace point_lio_obstacles
{
struct Frame
{
  std::vector<sentry_interfaces::ProvenancePoint> points;
  int64_t frame_ns{0}, newest_ns{0}, oldest_ns{0}, interval_start_ns{0}, interval_end_ns{0};
  bool valid{true};
  std::string diagnostic{"ok"};
};
}
#endif
