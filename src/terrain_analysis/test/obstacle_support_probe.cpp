// Copyright 2026 ITL
// Licensed under the Apache License, Version 2.0.
// Offline C1/C2/C3 probe over real-node classified diagnostic points. It does
// not publish ROS data or make an unavailable terrain frame usable.
#include <iomanip>
#include <iostream>
#include <string>
#include "terrain_analysis/obstacle_support.hpp"

int main(int argc, char ** argv)
{
  if (argc != 2) {return 2;}
  terrain_analysis::ObstacleSupport support;
  support.mode = argv[1];
  if (support.mode != "representative" && support.mode != "spatial" &&
    support.mode != "temporal") {return 2;}
  std::cout << std::setprecision(9);
  int64_t watermark, frame;
  double vehicle_x, vehicle_y;
  size_t count;
  while (std::cin >> watermark >> frame >> vehicle_x >> vehicle_y >> count) {
    if (count > support.max_points) {return 3;}
    std::vector<terrain_analysis::OutputPoint> points(count);
    for (auto & p : points) {
      if (!(std::cin >> p.x >> p.y >> p.z >> p.intensity >> p.source_time_ns >>
        p.origin.measurement_ns >> p.origin.frame_ns >> p.origin.index >>
        p.origin.generation >> p.origin.interval_ns)) {return 4;}
    }
    if (frame <= 0) {
      support.reset();
      std::cout << "F " << watermark << " 0 0 0 0 diagnostic_input_unavailable\n";
      continue;
    }
    const auto result = support.process(points, watermark, frame, vehicle_x, vehicle_y);
    std::cout << "F " << watermark << ' ' << result.available << ' ' << points.size() << ' '
              << result.points.size() << ' ' << result.decisions.size() << ' '
              << result.diagnostic << '\n';
    for (const auto & d : result.decisions) {
      const auto & p = d.point;
      std::cout << "D " << p.origin.frame_ns << ' ' << p.origin.index << ' '
                << p.x << ' ' << p.y << ' ' << p.z << ' ' << p.intensity << ' '
                << p.source_time_ns << ' ' << d.state << ' ' << d.neighbours << ' '
                << d.frames << '\n';
    }
  }
  return std::cin.eof() ? 0 : 5;
}
