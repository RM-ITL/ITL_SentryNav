// Copyright 2026 ITL
// Licensed under the Apache License, Version 2.0.
#ifndef TERRAIN_ANALYSIS__OBSTACLE_SUPPORT_HPP_
#define TERRAIN_ANALYSIS__OBSTACLE_SUPPORT_HPP_

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstring>
#include <deque>
#include <map>
#include <set>
#include <stdexcept>
#include <string>
#include <tuple>
#include <unordered_map>
#include <utility>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "terrain_analysis/terrain_validity.hpp"

namespace terrain_analysis
{
struct SupportDecision
{
  OutputPoint point;
  uint32_t state{0}, neighbours{0}, frames{0};
};
struct SupportResult
{
  bool available{true};
  std::string diagnostic{"ok"};
  std::vector<OutputPoint> points;
  std::vector<SupportDecision> decisions;
};

class ObstacleSupport
{
  using Cell = std::array<int, 3>;
  struct Hash
  {
    size_t operator()(const Cell & key) const
    {
      return static_cast<size_t>(key[0]) * 73856093ULL ^
             static_cast<size_t>(key[1]) * 19349669ULL ^
             static_cast<size_t>(key[2]) * 83492791ULL;
    }
  };
  struct Vote {int64_t frame, measured, expiry;};
  struct Track
  {
    OutputPoint latest;
    std::deque<Vote> votes;
  };
  enum class Coverage {Clear, NotClear, BudgetExceeded};

  std::vector<Track> tracks_;
  bool generation_seen_{false};
  uint32_t generation_{0};

  static Cell cell(const OutputPoint & p, double cell_size)
  {
    return {static_cast<int>(std::floor(p.x / cell_size)),
      static_cast<int>(std::floor(p.y / cell_size)),
      static_cast<int>(std::floor(p.z / cell_size))};
  }
  static double squaredDistance(const OutputPoint & a, const OutputPoint & b)
  {
    return (a.x-b.x)*(a.x-b.x) + (a.y-b.y)*(a.y-b.y) + (a.z-b.z)*(a.z-b.z);
  }
  double rangeFactor(const OutputPoint & point, double vehicle_x, double vehicle_y) const
  {
    if (!distance_adaptation) {return 0.0;}
    const double range = std::hypot(
      static_cast<double>(point.x) - vehicle_x,
      static_cast<double>(point.y) - vehicle_y);
    if (range <= adaptation_near_range) {return 0.0;}
    if (range >= adaptation_far_range) {return 1.0;}
    return (range - adaptation_near_range) /
           (adaptation_far_range - adaptation_near_range);
  }
  static SupportResult unavailable(SupportResult result, const std::string & diagnostic)
  {
    // A resource or evidence failure is atomic.  Diagnostic decisions already
    // computed may remain observable, but no partial geometry may escape as a
    // formally usable result.
    result.available = false;
    result.diagnostic = diagnostic;
    result.points.clear();
    return result;
  }

public:
  std::string mode{"off"};
  double leaf{0.05};
  double radius{0.05};
  double association_radius{0.08};
  double obstacle_height{0.05};
  int min_points{3};
  int min_frames{2};
  int ground_min_points{10};
  int64_t window_ns{300000000};
  int64_t weak_lease_ns{300000000};

  // Distance adaptation is deliberately disabled by default.  Enabling it
  // linearly interpolates support/association radii and the independent-point
  // requirement between vehicle-relative near/far ranges.  Production values
  // still require the plan's real-obstacle validation.
  bool distance_adaptation{false};
  double adaptation_near_range{0.0};
  double adaptation_far_range{10.0};
  double far_radius{0.05};
  double far_association_radius{0.08};
  int far_min_points{3};

  double clearance_radius{0.3};
  size_t max_points{100000};
  size_t max_tracks{2048};
  size_t max_neighbour_work{512};

  double supportRadiusFor(
    const OutputPoint & point, double vehicle_x = 0.0, double vehicle_y = 0.0) const
  {
    const double factor = rangeFactor(point, vehicle_x, vehicle_y);
    return radius + factor * (far_radius - radius);
  }
  double associationRadiusFor(
    const OutputPoint & point, double vehicle_x = 0.0, double vehicle_y = 0.0) const
  {
    const double factor = rangeFactor(point, vehicle_x, vehicle_y);
    return association_radius + factor * (far_association_radius - association_radius);
  }
  int supportPointsFor(
    const OutputPoint & point, double vehicle_x = 0.0, double vehicle_y = 0.0) const
  {
    const double factor = rangeFactor(point, vehicle_x, vehicle_y);
    // Ceil is conservative between grid endpoints: a reduced far-field count
    // becomes active only after the configured interpolation has reached it.
    return static_cast<int>(std::ceil(
      min_points + factor * (far_min_points - min_points) - 1e-12));
  }

  void configure(
    const rclcpp::Node::SharedPtr & node, double leaf_size, bool measurement_basis,
    bool independent_cloud_basis = false)
  {
    mode = node->declare_parameter<std::string>("obstacle_support_mode", "off");
    leaf = leaf_size;
    radius = node->declare_parameter<double>("obstacle_support_radius", radius);
    association_radius = node->declare_parameter<double>(
      "obstacle_association_radius", association_radius);
    min_points = node->declare_parameter<int>("obstacle_support_min_points", min_points);
    min_frames = node->declare_parameter<int>("obstacle_support_min_frames", min_frames);
    const double window = node->declare_parameter<double>("obstacle_support_window", 0.3);
    const double lease = node->declare_parameter<double>("obstacle_weak_lease", 0.3);

    distance_adaptation = node->declare_parameter<bool>(
      "obstacle_support_distance_adaptation", false);
    adaptation_near_range = node->declare_parameter<double>(
      "obstacle_support_near_range", adaptation_near_range);
    adaptation_far_range = node->declare_parameter<double>(
      "obstacle_support_far_range", adaptation_far_range);
    far_radius = node->declare_parameter<double>("obstacle_support_far_radius", radius);
    far_association_radius = node->declare_parameter<double>(
      "obstacle_association_far_radius", association_radius);
    far_min_points = node->declare_parameter<int>(
      "obstacle_support_far_min_points", min_points);

    clearance_radius = node->declare_parameter<double>(
      "obstacle_clearance_radius", clearance_radius);
    ground_min_points = node->declare_parameter<int>(
      "obstacle_clearance_min_points", ground_min_points);
    const int max_points_parameter = node->declare_parameter<int>(
      "obstacle_support_max_points", static_cast<int>(max_points));
    const int max_tracks_parameter = node->declare_parameter<int>(
      "obstacle_support_max_tracks", static_cast<int>(max_tracks));
    const int max_work_parameter = node->declare_parameter<int>(
      "obstacle_support_max_neighbour_work", static_cast<int>(max_neighbour_work));

    if (mode != "off" && mode != "representative" && mode != "spatial" &&
      mode != "temporal") {
      throw std::invalid_argument(
              "obstacle_support_mode must be off/representative/spatial/temporal");
    }
    if (mode != "off" && !measurement_basis && !independent_cloud_basis) {
      throw std::invalid_argument(
              "obstacle support requires original measurement identities or independent cloud input");
    }
    if (!std::isfinite(leaf) || leaf < 0.005 || leaf > 0.5 ||
      !std::isfinite(radius) || radius < 0.005 || radius > 0.5 ||
      !std::isfinite(far_radius) || far_radius < 0.005 || far_radius > 0.5 ||
      !std::isfinite(association_radius) || association_radius < radius ||
      association_radius > 0.5 ||
      !std::isfinite(far_association_radius) || far_association_radius < far_radius ||
      far_association_radius > 0.5 ||
      min_points < 1 || min_points > 32 || far_min_points < 1 || far_min_points > 32 ||
      min_frames < 1 || min_frames > 8 ||
      !std::isfinite(window) || window <= 0 || window > 1 ||
      !std::isfinite(lease) || lease < 0.3 || lease > 1 ||
      !std::isfinite(adaptation_near_range) || adaptation_near_range < 0 ||
      adaptation_near_range > 50 ||
      !std::isfinite(adaptation_far_range) ||
      adaptation_far_range <= adaptation_near_range || adaptation_far_range > 100 ||
      !std::isfinite(clearance_radius) || clearance_radius < 0.05 ||
      clearance_radius > 1.0 || ground_min_points < 1 || ground_min_points > 64 ||
      max_points_parameter < 1 || max_points_parameter > 100000 ||
      max_tracks_parameter < 1 || max_tracks_parameter > 65536 ||
      max_work_parameter < 1 || max_work_parameter > 100000) {
      throw std::invalid_argument("invalid obstacle support limits");
    }
    window_ns = static_cast<int64_t>(window * 1e9);
    weak_lease_ns = static_cast<int64_t>(lease * 1e9);
    max_points = static_cast<size_t>(max_points_parameter);
    max_tracks = static_cast<size_t>(max_tracks_parameter);
    max_neighbour_work = static_cast<size_t>(max_work_parameter);
  }

  void reset()
  {
    tracks_.clear();
    generation_seen_ = false;
    generation_ = 0;
  }

  SupportResult process(
    const std::vector<OutputPoint> & input, int64_t watermark, int64_t current_frame,
    double vehicle_x = 0.0, double vehicle_y = 0.0)
  {
    SupportResult result;
    if (mode == "off") {result.points = input; return result;}
    if (watermark <= 0 || current_frame <= 0 || !std::isfinite(vehicle_x) ||
      !std::isfinite(vehicle_y)) {
      return unavailable(std::move(result), "support_time_or_pose_invalid");
    }
    if (input.size() > max_points) {
      return unavailable(std::move(result), "support_input_overflow");
    }

    bool input_generation_seen = false;
    uint32_t input_generation = 0;
    for (const auto & point : input) {
      if (point.origin.index == sentry_interfaces::no_point_identity ||
        point.origin.frame_ns <= 0) {
        return unavailable(std::move(result), "support_identity_missing");
      }
      if (!std::isfinite(point.x) || !std::isfinite(point.y) ||
        !std::isfinite(point.z) || !std::isfinite(point.intensity) ||
        point.origin.measurement_ns < point.origin.frame_ns ||
        point.source_time_ns <= watermark) {
        return unavailable(std::move(result), "support_point_invalid");
      }
      if (!input_generation_seen) {
        input_generation = point.origin.generation;
        input_generation_seen = true;
      } else if (point.origin.generation != input_generation) {
        return unavailable(std::move(result), "support_generation_mixed");
      }
    }

    // Process a frame transactionally.  A budget/capacity failure must not
    // leave partial temporal votes that could confirm a later frame.
    std::vector<Track> working_tracks = tracks_;
    bool working_generation_seen = generation_seen_;
    uint32_t working_generation = generation_;
    if (input_generation_seen) {
      if (working_generation_seen && input_generation < working_generation) {
        return unavailable(std::move(result), "support_generation_regressed");
      }
      if (!working_generation_seen || input_generation > working_generation) {
        working_tracks.clear();
        working_generation = input_generation;
        working_generation_seen = true;
      }
    }

    std::vector<OutputPoint> unique;
    std::set<std::tuple<uint32_t, int64_t, uint32_t>> identities;
    std::map<std::array<int, 4>, size_t> representatives;
    std::unordered_map<Cell, std::vector<size_t>, Hash> obstacle_cells;
    const double support_cell_size = distance_adaptation ?
      std::max(radius, far_radius) : radius;
    for (const auto & point : input) {
      if (!identities.emplace(
          point.origin.generation, point.origin.frame_ns, point.origin.index).second) {
        continue;
      }
      const size_t index = unique.size();
      unique.push_back(point);
      const bool obstacle = point.intensity >= obstacle_height;
      const auto xyz_cell = cell(point, leaf);
      const std::array<int, 4> key{xyz_cell[0], xyz_cell[1], xyz_cell[2], obstacle};
      auto old = representatives.find(key);
      if (old == representatives.end() ||
        unique[old->second].origin.frame_ns < point.origin.frame_ns) {
        representatives[key] = index;
      } else if (unique[old->second].origin.frame_ns == point.origin.frame_ns) {
        OutputPoint centre;
        centre.x = (xyz_cell[0] + 0.5) * leaf;
        centre.y = (xyz_cell[1] + 0.5) * leaf;
        centre.z = (xyz_cell[2] + 0.5) * leaf;
        if (squaredDistance(point, centre) < squaredDistance(unique[old->second], centre)) {
          old->second = index;
        }
      }
      if (obstacle) {obstacle_cells[cell(point, support_cell_size)].push_back(index);}
    }

    std::vector<OutputPoint> fresh_ground;
    std::unordered_map<Cell, std::vector<size_t>, Hash> ground_cells;
    for (const auto & entry : representatives) {
      const auto & point = unique[entry.second];
      if (point.intensity < obstacle_height && point.origin.frame_ns == current_frame) {
        auto key = cell(point, clearance_radius);
        key[2] = 0;
        ground_cells[key].push_back(fresh_ground.size());
        fresh_ground.push_back(point);
      }
    }
    const auto clear_coverage = [&](const OutputPoint & point) {
        int count = 0;
        size_t work = 0;
        const auto key = cell(point, clearance_radius);
        for (int dx = -1; dx <= 1; ++dx) {
          for (int dy = -1; dy <= 1; ++dy) {
            const auto found = ground_cells.find({key[0]+dx, key[1]+dy, 0});
            if (found == ground_cells.end()) {continue;}
            for (const auto index : found->second) {
              if (++work > max_neighbour_work) {return Coverage::BudgetExceeded;}
              const auto & ground = fresh_ground[index];
              if ((point.x-ground.x)*(point.x-ground.x) +
                (point.y-ground.y)*(point.y-ground.y) <=
                clearance_radius * clearance_radius && ++count >= ground_min_points) {
                return Coverage::Clear;
              }
            }
          }
        }
        return Coverage::NotClear;
      };

    working_tracks.erase(
      std::remove_if(working_tracks.begin(), working_tracks.end(), [&](const Track & track) {
        return track.latest.origin.measurement_ns <= watermark &&
               watermark - track.latest.origin.measurement_ns >= window_ns;
      }), working_tracks.end());
    std::unordered_map<Cell, std::vector<size_t>, Hash> track_cells;
    const double track_cell_size = distance_adaptation ?
      std::max(association_radius, far_association_radius) : association_radius;
    for (size_t i = 0; i < working_tracks.size(); ++i) {
      track_cells[cell(working_tracks[i].latest, track_cell_size)].push_back(i);
    }

    for (const auto & entry : representatives) {
      OutputPoint point = unique[entry.second];
      if (point.intensity < obstacle_height || mode == "representative") {
        result.points.push_back(point);
        if (point.intensity >= obstacle_height) {
          result.decisions.push_back({point, 1, 1, 1});
        }
        continue;
      }
      if (mode == "temporal" && point.origin.frame_ns != current_frame) {
        result.decisions.push_back({point, 5, 0, 0});
        const auto coverage = clear_coverage(point);
        if (coverage == Coverage::BudgetExceeded) {
          return unavailable(std::move(result), "coverage_neighbour_budget");
        }
        if (coverage != Coverage::Clear) {
          return unavailable(std::move(result), "historical_geometry_without_new_coverage");
        }
        continue;
      }

      const double point_radius = supportRadiusFor(point, vehicle_x, vehicle_y);
      const int required_points = supportPointsFor(point, vehicle_x, vehicle_y);
      uint32_t neighbours = 0;
      int64_t support_expiry = point.source_time_ns;
      size_t work = 0;
      const auto key = cell(point, support_cell_size);
      for (int dx = -1; dx <= 1 && neighbours < static_cast<uint32_t>(required_points); ++dx) {
        for (int dy = -1; dy <= 1 && neighbours < static_cast<uint32_t>(required_points); ++dy) {
          for (int dz = -1; dz <= 1 && neighbours < static_cast<uint32_t>(required_points); ++dz) {
            const auto found = obstacle_cells.find({key[0]+dx, key[1]+dy, key[2]+dz});
            if (found == obstacle_cells.end()) {continue;}
            for (const auto index : found->second) {
              if (++work > max_neighbour_work) {
                return unavailable(std::move(result), "support_neighbour_budget");
              }
              const auto & other = unique[index];
              if (other.origin.frame_ns == point.origin.frame_ns &&
                other.origin.index != point.origin.index &&
                squaredDistance(other, point) <= point_radius * point_radius) {
                ++neighbours;
                support_expiry = std::min(support_expiry, other.source_time_ns);
                if (neighbours >= static_cast<uint32_t>(required_points)) {break;}
              }
            }
          }
        }
      }

      uint32_t frames = 1;
      uint32_t state = 1;
      if (neighbours < static_cast<uint32_t>(required_points)) {
        state = 3;  // Weak evidence is an immediate temporary obstacle, never a free ray.
        point.source_time_ns = std::min(
          point.source_time_ns, point.origin.measurement_ns + weak_lease_ns);
        if (mode == "temporal" && point.origin.frame_ns == current_frame) {
          const double point_association_radius = associationRadiusFor(
            point, vehicle_x, vehicle_y);
          const auto track_key = cell(point, track_cell_size);
          size_t best = working_tracks.size();
          double distance = point_association_radius * point_association_radius;
          size_t track_work = 0;
          for (int dx = -1; dx <= 1; ++dx) {
            for (int dy = -1; dy <= 1; ++dy) {
              for (int dz = -1; dz <= 1; ++dz) {
                const auto found = track_cells.find(
                  {track_key[0]+dx, track_key[1]+dy, track_key[2]+dz});
                if (found == track_cells.end()) {continue;}
                for (const auto index : found->second) {
                  if (++track_work > max_neighbour_work) {
                    return unavailable(std::move(result), "track_neighbour_budget");
                  }
                  const double candidate = squaredDistance(point, working_tracks[index].latest);
                  if (candidate < distance) {distance = candidate; best = index;}
                }
              }
            }
          }
          if (best == working_tracks.size()) {
            if (working_tracks.size() >= max_tracks) {
              return unavailable(std::move(result), "track_capacity_exceeded");
            }
            best = working_tracks.size();
            working_tracks.push_back({point, {}});
            track_cells[track_key].push_back(best);
          }
          auto & track = working_tracks[best];
          // A temporal window never renews a producer/ground lease. Expired
          // votes are no longer evidence for the current, still-live return;
          // drop them before deciding strong vs immediate weak occupancy.
          track.votes.erase(std::remove_if(track.votes.begin(), track.votes.end(),
            [&](const Vote & vote) {
              return watermark >= vote.expiry || (vote.measured <= watermark &&
                     watermark - vote.measured >= window_ns);
            }), track.votes.end());
          if (std::none_of(track.votes.begin(), track.votes.end(), [&](const Vote & vote) {
              return vote.frame == point.origin.frame_ns;
            })) {
            track.votes.push_back({point.origin.frame_ns, point.origin.measurement_ns,
              unique[entry.second].source_time_ns});
          }
          while (track.votes.size() > 8) {track.votes.pop_front();}
          track.latest = point;
          frames = static_cast<uint32_t>(track.votes.size());
          if (frames >= static_cast<uint32_t>(min_frames)) {
            state = 2;
            point.source_time_ns = unique[entry.second].source_time_ns;
            // Only the newest required independent frames support this decision.
            for (auto it = track.votes.end() - min_frames; it != track.votes.end(); ++it) {
              point.source_time_ns = std::min(
                point.source_time_ns, std::min(it->expiry, it->measured + window_ns));
            }
          }
        }
      } else {
        point.source_time_ns = support_expiry;
      }

      if (point.source_time_ns <= watermark) {
        state = 4;
        const auto coverage = clear_coverage(point);
        if (coverage == Coverage::BudgetExceeded) {
          return unavailable(std::move(result), "coverage_neighbour_budget");
        }
        if (coverage != Coverage::Clear) {
          return unavailable(std::move(result), "candidate_expired_without_new_coverage");
        }
      } else {
        result.points.push_back(point);
      }
      result.decisions.push_back({point, state, neighbours, frames});
    }

    tracks_ = std::move(working_tracks);
    generation_seen_ = working_generation_seen;
    generation_ = working_generation;
    return result;
  }
};

inline sensor_msgs::msg::PointCloud2 supportDebugCloud(
  const std::vector<SupportDecision> & decisions, const std_msgs::msg::Header & header)
{
  std::vector<sentry_interfaces::ProvenancePoint> points;
  for (const auto & decision : decisions) {
    const auto & point = decision.point;
    points.push_back({point.x, point.y, point.z, point.intensity,
      point.origin, point.source_time_ns});
  }
  auto cloud = sentry_interfaces::provenanceCloud(points, header);
  auto old = std::move(cloud.data);
  cloud.point_step = 68;
  cloud.row_step = cloud.point_step * cloud.width;
  cloud.data.resize(cloud.row_step);
  const char * names[] = {"support_state", "support_points", "support_frames"};
  for (size_t i = 0; i < 3; ++i) {
    sensor_msgs::msg::PointField field;
    field.name = names[i];
    field.offset = 56 + 4*i;
    field.count = 1;
    field.datatype = sensor_msgs::msg::PointField::UINT32;
    cloud.fields.push_back(field);
  }
  for (size_t i = 0; i < decisions.size(); ++i) {
    auto * data = cloud.data.data() + i * cloud.point_step;
    std::memcpy(data, old.data() + i * 56, 56);
    const uint32_t values[] = {
      decisions[i].state, decisions[i].neighbours, decisions[i].frames};
    std::memcpy(data + 56, values, 12);
  }
  return cloud;
}
}  // namespace terrain_analysis
#endif  // TERRAIN_ANALYSIS__OBSTACLE_SUPPORT_HPP_
