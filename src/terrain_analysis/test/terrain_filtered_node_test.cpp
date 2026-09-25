// Copyright 2026 ITL
// Licensed under the Apache License, Version 2.0.
//
// C filtered-path real-node contract.  This test intentionally drives the
// production pairing keys: fine cloud header = raw measurement watermark,
// ObstacleCloudStatus.interval_end = registered_scan watermark.

#include <gtest/gtest.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdlib>
#include <cstring>
#include <memory>
#include <set>
#include <string>
#include <sys/wait.h>
#include <thread>
#include <vector>

#include "ament_index_cpp/get_package_prefix.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "sentry_interfaces/msg/obstacle_cloud_status.hpp"
#include "sentry_interfaces/msg/terrain_cloud_status.hpp"
#include "sentry_interfaces/point_provenance.hpp"
#include "terrain_analysis/terrain_validity.hpp"

namespace
{
using namespace std::chrono_literals;

struct SupportObservation
{
  terrain_analysis::OutputPoint point;
  uint32_t state{0};
  uint32_t neighbours{0};
  uint32_t frames{0};
};

struct ObservedFrame
{
  bool has_status{false};
  bool has_cloud{false};
  bool has_candidates{false};
  sentry_interfaces::msg::TerrainCloudStatus status;
  std::vector<terrain_analysis::OutputPoint> points;
  std::vector<SupportObservation> candidates;
};

std::vector<std::vector<float>> groundCluster()
{
  std::vector<std::vector<float>> ground;
  for (int x = 0; x < 4; ++x) {
    for (int y = 0; y < 4; ++y) {
      ground.push_back({1.91F + x * 0.06F, -0.09F + y * 0.06F, 0.0F});
    }
  }
  return ground;
}

sensor_msgs::msg::PointCloud2 registeredCloud(
  int64_t stamp_ns, const std::vector<std::vector<float>> & xyz)
{
  sensor_msgs::msg::PointCloud2 cloud;
  cloud.fields.resize(4);
  const char * names[4] = {"x", "y", "z", "intensity"};
  for (size_t i = 0; i < 4; ++i) {
    cloud.fields[i].name = names[i];
    cloud.fields[i].datatype = sensor_msgs::msg::PointField::FLOAT32;
    cloud.fields[i].offset = static_cast<uint32_t>(i * 4);
    cloud.fields[i].count = 1;
  }
  cloud.header.stamp = terrain_analysis::nsToStamp(stamp_ns);
  cloud.header.frame_id = "odom";
  cloud.height = 1;
  cloud.width = static_cast<uint32_t>(xyz.size());
  cloud.is_dense = true;
  cloud.is_bigendian = false;
  cloud.point_step = 16;
  cloud.row_step = cloud.point_step * cloud.width;
  cloud.data.resize(cloud.row_step);
  for (size_t i = 0; i < xyz.size(); ++i) {
    const float values[4] = {xyz[i][0], xyz[i][1], xyz[i][2], 0.0F};
    std::memcpy(cloud.data.data() + i * cloud.point_step, values, sizeof(values));
  }
  return cloud;
}

struct FinePair
{
  sensor_msgs::msg::PointCloud2 cloud;
  sentry_interfaces::msg::ObstacleCloudStatus status;
};

std::vector<std::vector<float>> defaultObstacleCluster()
{
  return {{2.001F, 0.001F, 0.18F}, {2.039F, 0.001F, 0.18F}};
}

std::vector<std::vector<float>> spatialObstacleCluster()
{
  // Four independent returns occupy four neighbouring 5 cm cells while all
  // pairwise distances remain within the default 8 cm support radius.
  return {
    {2.001F, 0.001F, 0.18F}, {2.051F, 0.001F, 0.18F},
    {2.001F, 0.051F, 0.18F}, {2.051F, 0.051F, 0.18F}};
}

FinePair finePairWithObstacles(
  int64_t frame_ns, int64_t measurement_ns, int64_t registered_ns,
  int64_t expiry_ns, uint32_t generation,
  const std::vector<std::vector<float>> & obstacles,
  bool include_ground = true, bool healthy = true, bool complete = true,
  bool degraded = false, const std::string & diagnostic = "ok",
  bool duplicate_obstacle_identity = false)
{
  std::vector<sentry_interfaces::ProvenancePoint> points;
  const auto ground = groundCluster();
  points.reserve((include_ground ? ground.size() : 0U) + obstacles.size());
  uint32_t index = 0;
  const auto append = [&](float x, float y, float z, uint32_t point_index) {
      sentry_interfaces::ProvenancePoint point;
      point.x = x;
      point.y = y;
      point.z = z;
      point.intensity = 0.0F;  // raw fine candidates are classified in world frame downstream.
      point.source.measurement_ns = measurement_ns;
      point.source.frame_ns = frame_ns;
      point.source.index = point_index;
      point.source.generation = generation;
      point.source.interval_ns = frame_ns;
      point.expiry_ns = expiry_ns;
      points.push_back(point);
    };
  if (include_ground) {
    for (const auto & xyz : ground) {
      append(xyz[0], xyz[1], xyz[2], index++);
    }
  }
  for (const auto & xyz : obstacles) {
    const uint32_t obstacle_index = duplicate_obstacle_identity && !obstacles.empty() ?
      static_cast<uint32_t>(include_ground ? ground.size() : 0U) : index;
    append(xyz[0], xyz[1], xyz[2], obstacle_index);
    if (!duplicate_obstacle_identity) {
      ++index;
    }
  }

  std_msgs::msg::Header header;
  header.frame_id = "odom";
  header.stamp = terrain_analysis::nsToStamp(measurement_ns);

  FinePair pair;
  pair.cloud = sentry_interfaces::provenanceCloud(points, header);
  pair.status.header.frame_id = "camera_init";
  pair.status.header.stamp = terrain_analysis::nsToStamp(measurement_ns);
  pair.status.healthy = healthy;
  pair.status.complete = complete;
  pair.status.degraded = degraded;
  pair.status.reset_generation = generation;
  pair.status.input_points = static_cast<uint32_t>(points.size());
  pair.status.output_points = static_cast<uint32_t>(points.size());
  pair.status.interval_start = terrain_analysis::nsToStamp(frame_ns);
  pair.status.interval_end = terrain_analysis::nsToStamp(registered_ns);
  pair.status.oldest_measurement = terrain_analysis::nsToStamp(measurement_ns);
  pair.status.diagnostic = diagnostic;
  return pair;
}

FinePair finePair(
  int64_t frame_ns, int64_t measurement_ns, int64_t registered_ns,
  int64_t expiry_ns, uint32_t generation = 1)
{
  return finePairWithObstacles(
    frame_ns, measurement_ns, registered_ns, expiry_ns, generation,
    defaultObstacleCluster());
}

bool parseSupportCloud(
  const sensor_msgs::msg::PointCloud2 & cloud,
  std::vector<SupportObservation> & observations)
{
  observations.clear();
  std::vector<terrain_analysis::OutputPoint> points;
  if (!terrain_analysis::parseTimedCloud(cloud, points) ||
    points.size() != cloud.width) {
    return false;
  }
  const auto find_field = [&cloud](const char * name) {
      return std::find_if(cloud.fields.begin(), cloud.fields.end(),
        [name](const sensor_msgs::msg::PointField & field) {
          return field.name == name;
        });
    };
  const char * names[3] = {"support_state", "support_points", "support_frames"};
  uint32_t offsets[3] = {0, 0, 0};
  for (size_t i = 0; i < 3; ++i) {
    const auto field = find_field(names[i]);
    if (field == cloud.fields.end() ||
      field->datatype != sensor_msgs::msg::PointField::UINT32 ||
      field->count != 1 || field->offset > cloud.point_step - 4) {
      return false;
    }
    offsets[i] = field->offset;
  }
  observations.reserve(points.size());
  for (size_t i = 0; i < points.size(); ++i) {
    SupportObservation observation;
    observation.point = points[i];
    const auto * data = cloud.data.data() + i * cloud.point_step;
    std::memcpy(&observation.state, data + offsets[0], sizeof(uint32_t));
    std::memcpy(&observation.neighbours, data + offsets[1], sizeof(uint32_t));
    std::memcpy(&observation.frames, data + offsets[2], sizeof(uint32_t));
    observations.push_back(observation);
  }
  return true;
}

class FilteredTerrainHarness
{
public:
  FilteredTerrainHarness()
  {
    if (!rclcpp::ok()) {
      int argc = 0;
      rclcpp::init(argc, nullptr);
    }
    node_ = rclcpp::Node::make_shared("terrain_filtered_node_test");
    registered_pub_ = node_->create_publisher<sensor_msgs::msg::PointCloud2>(
      "/uut_filtered/registered_scan", 5);
    fine_pub_ = node_->create_publisher<sensor_msgs::msg::PointCloud2>(
      "/uut_filtered/registered_scan_obstacles", rclcpp::SensorDataQoS());
    fine_status_pub_ =
      node_->create_publisher<sentry_interfaces::msg::ObstacleCloudStatus>(
        "/uut_filtered/obstacle_cloud_status", 10);
    terrain_status_sub_ =
      node_->create_subscription<sentry_interfaces::msg::TerrainCloudStatus>(
        "/uut_filtered/terrain_map_status", 10,
        [this](sentry_interfaces::msg::TerrainCloudStatus::ConstSharedPtr msg) {
          status_messages_.push_back(*msg);
        });
    terrain_cloud_sub_ = node_->create_subscription<sensor_msgs::msg::PointCloud2>(
      "/uut_filtered/terrain_map", 10,
      [this](sensor_msgs::msg::PointCloud2::ConstSharedPtr msg) {
        cloud_messages_.push_back(*msg);
      });
    candidate_sub_ = node_->create_subscription<sensor_msgs::msg::PointCloud2>(
      "/uut_filtered/terrain_candidates", 10,
      [this](sensor_msgs::msg::PointCloud2::ConstSharedPtr msg) {
        candidate_messages_.push_back(*msg);
      });
  }

  ~FilteredTerrainHarness()
  {
    if (child_pid_ > 0) {
      kill(child_pid_, SIGTERM);
      int status = 0;
      waitpid(child_pid_, &status, 0);
      child_pid_ = -1;
    }
    candidate_sub_.reset();
    terrain_cloud_sub_.reset();
    terrain_status_sub_.reset();
    registered_pub_.reset();
    fine_pub_.reset();
    fine_status_pub_.reset();
    node_.reset();
    if (rclcpp::ok()) {
      rclcpp::shutdown();
    }
  }

  bool start(const std::string & support_mode = "representative", bool mask_unknown = false,
    bool dynamic_clear = false)
  {
    support_mode_ = support_mode;
    const std::string prefix = ament_index_cpp::get_package_prefix("terrain_analysis");
    const std::string command = prefix +
      "/lib/terrain_analysis/terrainAnalysis --ros-args -r __ns:=/uut_filtered "
      "-p decayTime:=0.5 -p noDecayDis:=0.0 -p minBlockPointNum:=10 "
      "-p useSorting:=false -p scanVoxelSize:=0.05 "
      "-p clearDyObs:=" + std::string(dynamic_clear ? "true" : "false") + " " +
      "-p minRelZ:=-1.5 -p maxRelZ:=0.2 -p disRatioZ:=0.2 "
      "-p vehicleHeight:=0.65 -p ground_required_radius:=5.0 "
      "-p voxelPointUpdateThre:=100 -p voxelTimeUpdateThre:=1.0 "
      "-p strict_validity:=true -p obstacle_cloud_mode:=filtered "
      "-p mask_unknown_ground:=" + std::string(mask_unknown ? "true" : "false") + " " +
      "-p obstacle_support_mode:=" + support_mode_ +
      " -p obstacle_support_radius:=0.08 -p obstacle_association_radius:=0.12 "
      "-p obstacle_support_min_points:=3 -p obstacle_support_min_frames:=2 "
      "-p obstacle_cloud_pair_wait_s:=0.2 "
      "> /tmp/terrain_filtered_uut_" + std::to_string(getpid()) +
      ".log 2>&1 & echo $!";
    FILE * pipe = popen(command.c_str(), "r");
    if (pipe == nullptr) {return false;}
    char buffer[64] = {0};
    const char * read_result = fgets(buffer, sizeof(buffer), pipe);
    pclose(pipe);
    if (read_result == nullptr) {return false;}
    child_pid_ = static_cast<pid_t>(std::atoi(buffer));
    if (child_pid_ <= 0) {return false;}

    const auto deadline = std::chrono::steady_clock::now() + 10s;
    while (std::chrono::steady_clock::now() < deadline) {
      rclcpp::spin_some(node_);
      const bool subscriptions_ready = registered_pub_->get_subscription_count() > 0 &&
        fine_pub_->get_subscription_count() > 0 &&
        fine_status_pub_->get_subscription_count() > 0;
      const bool publishers_ready = node_->count_publishers("/uut_filtered/terrain_map_status") > 0 &&
        node_->count_publishers("/uut_filtered/terrain_map") > 0 &&
        node_->count_publishers("/uut_filtered/terrain_candidates") > 0;
      if (subscriptions_ready && publishers_ready) {return true;}
      if (kill(child_pid_, 0) != 0) {return false;}
      std::this_thread::sleep_for(20ms);
    }
    return false;
  }

  ObservedFrame publish(
    int64_t registered_ns, const FinePair * fine, bool expect_cloud,
    bool expect_candidates = false, double timeout_s = 2.0, bool coarse_ground = true)
  {
    status_messages_.clear();
    cloud_messages_.clear();
    candidate_messages_.clear();
    if (fine != nullptr) {
      // Deliver the best-effort cloud first and let the UUT consume it before
      // publishing the reliable status.  If status wins discovery/callback
      // scheduling, ready() correctly waits but the short production pairing
      // budget can expire before a dropped first best-effort sample is retried.
      // Keep the production QoS and remove that test-harness race instead of
      // accepting obstacle_cloud_unpaired as an expiry result.
      for (int i = 0; i < 10; ++i) {
        fine_pub_->publish(fine->cloud);
        rclcpp::spin_some(node_);
        std::this_thread::sleep_for(5ms);
      }
      for (int i = 0; i < 3; ++i) {
        fine_status_pub_->publish(fine->status);
        rclcpp::spin_some(node_);
        std::this_thread::sleep_for(10ms);
      }
    }
    registered_pub_->publish(registeredCloud(registered_ns,
      coarse_ground ? groundCluster() : std::vector<std::vector<float>>{}));

    const auto deadline = std::chrono::steady_clock::now() +
      std::chrono::duration_cast<std::chrono::steady_clock::duration>(
        std::chrono::duration<double>(timeout_s));
    auto next_pair_retry = std::chrono::steady_clock::now() + 10ms;
    while (std::chrono::steady_clock::now() < deadline) {
      if (fine != nullptr && std::chrono::steady_clock::now() >= next_pair_retry) {
        fine_pub_->publish(fine->cloud);
        fine_status_pub_->publish(fine->status);
        next_pair_retry = std::chrono::steady_clock::now() + 20ms;
      }
      rclcpp::spin_some(node_);
      const auto status = statusFor(registered_ns);
      const auto cloud = cloudFor(registered_ns);
      const auto candidates = candidateFor(registered_ns);
      if (status != status_messages_.end() && (!expect_cloud || cloud != cloud_messages_.end()) &&
        (!expect_candidates || candidates != candidate_messages_.end())) {
        return observed(status, cloud, candidates);
      }
      std::this_thread::sleep_for(2ms);
    }
    return observed(
      statusFor(registered_ns), cloudFor(registered_ns), candidateFor(registered_ns));
  }

private:
  std::vector<sentry_interfaces::msg::TerrainCloudStatus>::iterator statusFor(
    int64_t stamp_ns)
  {
    return std::find_if(status_messages_.begin(), status_messages_.end(),
      [stamp_ns](const sentry_interfaces::msg::TerrainCloudStatus & msg) {
        return terrain_analysis::stampToNs(msg.header.stamp) == stamp_ns;
      });
  }

  std::vector<sensor_msgs::msg::PointCloud2>::iterator cloudFor(int64_t stamp_ns)
  {
    return std::find_if(cloud_messages_.begin(), cloud_messages_.end(),
      [stamp_ns](const sensor_msgs::msg::PointCloud2 & msg) {
        return terrain_analysis::stampToNs(msg.header.stamp) == stamp_ns;
      });
  }

  std::vector<sensor_msgs::msg::PointCloud2>::iterator candidateFor(int64_t stamp_ns)
  {
    return std::find_if(candidate_messages_.begin(), candidate_messages_.end(),
      [stamp_ns](const sensor_msgs::msg::PointCloud2 & msg) {
        return terrain_analysis::stampToNs(msg.header.stamp) == stamp_ns;
      });
  }

  ObservedFrame observed(
    std::vector<sentry_interfaces::msg::TerrainCloudStatus>::iterator status,
    std::vector<sensor_msgs::msg::PointCloud2>::iterator cloud,
    std::vector<sensor_msgs::msg::PointCloud2>::iterator candidates)
  {
    ObservedFrame result;
    if (status != status_messages_.end()) {
      result.has_status = true;
      result.status = *status;
    }
    if (cloud != cloud_messages_.end()) {
      result.has_cloud = terrain_analysis::parseTimedCloud(*cloud, result.points);
      if (!result.has_cloud) {result.points.clear();}
    }
    if (candidates != candidate_messages_.end()) {
      result.has_candidates = parseSupportCloud(*candidates, result.candidates);
      if (!result.has_candidates) {result.candidates.clear();}
    }
    return result;
  }

  rclcpp::Node::SharedPtr node_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr registered_pub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr fine_pub_;
  rclcpp::Publisher<sentry_interfaces::msg::ObstacleCloudStatus>::SharedPtr fine_status_pub_;
  rclcpp::Subscription<sentry_interfaces::msg::TerrainCloudStatus>::SharedPtr terrain_status_sub_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr terrain_cloud_sub_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr candidate_sub_;
  std::vector<sentry_interfaces::msg::TerrainCloudStatus> status_messages_;
  std::vector<sensor_msgs::msg::PointCloud2> cloud_messages_;
  std::vector<sensor_msgs::msg::PointCloud2> candidate_messages_;
  std::string support_mode_{"representative"};
  pid_t child_pid_{-1};
};

TEST(TerrainFilteredNode, PairedFineCloudKeepsActualRepresentativeProvenanceAndDeadline)
{
  FilteredTerrainHarness harness;
  ASSERT_TRUE(harness.start());
  const int64_t frame_ns = 100000000000LL;
  const int64_t measurement_ns = frame_ns + 90000000LL;
  const int64_t registered_ns = frame_ns + 100000000LL;
  const int64_t expiry_ns = measurement_ns + 300000000LL;
  const auto fine = finePair(frame_ns, measurement_ns, registered_ns, expiry_ns);

  const auto result = harness.publish(registered_ns, &fine, true);
  ASSERT_TRUE(result.has_status);
  ASSERT_TRUE(result.has_cloud);
  EXPECT_TRUE(result.status.ground_valid);
  EXPECT_TRUE(result.status.output_valid);
  EXPECT_EQ(result.status.diagnostic, "ok");
  EXPECT_EQ(result.status.output_points, result.points.size());
  EXPECT_EQ(terrain_analysis::stampToNs(result.status.watermark), registered_ns);
  EXPECT_EQ(terrain_analysis::stampToNs(result.status.valid_until), expiry_ns)
    << "filtered deadline must come from real fine evidence, not fall back to watermark";
  EXPECT_EQ(terrain_analysis::stampToNs(result.status.oldest_source), measurement_ns);

  std::vector<terrain_analysis::OutputPoint> obstacles;
  std::copy_if(result.points.begin(), result.points.end(), std::back_inserter(obstacles),
    [](const terrain_analysis::OutputPoint & point) {return point.intensity > 0.10F;});
  ASSERT_EQ(obstacles.size(), 1U);
  const auto & obstacle = obstacles.front();
  EXPECT_TRUE(std::abs(obstacle.x - 2.001F) < 1e-6F ||
    std::abs(obstacle.x - 2.039F) < 1e-6F);
  EXPECT_GT(std::abs(obstacle.x - 2.020F), 0.01F)
    << "C1 may select a source return but must not emit their arithmetic midpoint";
  EXPECT_NE(obstacle.origin.index, sentry_interfaces::no_point_identity);
  EXPECT_EQ(obstacle.origin.frame_ns, frame_ns);
  EXPECT_EQ(obstacle.origin.measurement_ns, measurement_ns);
  EXPECT_EQ(obstacle.source_time_ns, expiry_ns);
  for (const auto & point : result.points) {
    EXPECT_EQ(point.source_time_ns, expiry_ns);
    EXPECT_EQ(point.origin.generation, 1U);
  }
}

TEST(TerrainFilteredNode, FineGroundWorksWithoutCoarseGroundAndCannotBorrowCoarseSupport)
{
  FilteredTerrainHarness harness;
  ASSERT_TRUE(harness.start("representative", false, true));
  const int64_t frame = 150000000000LL;
  const auto fine = finePair(frame, frame + 90000000LL, frame + 100000000LL,
    frame + 390000000LL);
  const auto valid = harness.publish(frame + 100000000LL, &fine, true, false, 2.0, false);
  ASSERT_TRUE(valid.has_status);
  EXPECT_TRUE(valid.has_cloud);
  EXPECT_TRUE(valid.status.output_valid);
  EXPECT_EQ(valid.status.diagnostic, "ok");

  // A current fine frame with only obstacles must not inherit the preceding
  // fine ground, nor the freshly supplied healthy coarse ground cluster.
  const auto no_ground = finePairWithObstacles(
    frame + 100000000LL, frame + 190000000LL, frame + 200000000LL,
    frame + 490000000LL, 1, defaultObstacleCluster(), false);
  const auto invalid = harness.publish(frame + 200000000LL, &no_ground, false);
  ASSERT_TRUE(invalid.has_status);
  EXPECT_FALSE(invalid.has_cloud);
  EXPECT_FALSE(invalid.status.output_valid);
  EXPECT_FALSE(invalid.status.ground_valid);
  EXPECT_EQ(invalid.status.diagnostic, "ground_support_missing");
}

TEST(TerrainFilteredNode, PartialOutputPreservesUnknownRegionWithoutClaimingValidGround)
{
  FilteredTerrainHarness harness;
  ASSERT_TRUE(harness.start("representative", true));
  const int64_t frame = rclcpp::Clock().now().nanoseconds();
  auto fine = finePairWithObstacles(frame, frame + 90000000LL, frame + 100000000LL,
    frame + 500000000LL, 1, {{2.01F, 0.01F, .15F}, {3.2F, 0.01F, .15F}});
  const auto result = harness.publish(frame + 100000000LL, &fine, true, true, 2.0, false);
  ASSERT_TRUE(result.has_status);
  ASSERT_TRUE(result.has_cloud);
  EXPECT_TRUE(result.status.output_valid);
  EXPECT_FALSE(result.status.ground_valid);
  EXPECT_TRUE(result.status.partial_output);
  EXPECT_FALSE(result.status.degraded);
  ASSERT_EQ(result.status.unknown_bounds.size(), 4u);
  const auto & bounds = result.status.unknown_bounds;
  EXPECT_LT(bounds[0], 3.2F); EXPECT_GT(bounds[2], 3.2F);
  EXPECT_LT(bounds[1], .01F); EXPECT_GT(bounds[3], .01F);
  EXPECT_TRUE(std::any_of(result.points.begin(), result.points.end(), [](const auto & p) {
    return p.intensity >= .05F && p.x < 2.2F;
  }));
  EXPECT_TRUE(std::none_of(result.points.begin(), result.points.end(), [](const auto & p) {
    return p.x > 3.0F;
  }));
  EXPECT_EQ(result.status.unexplained_points, 1u);
  EXPECT_LE(terrain_analysis::stampToNs(result.status.valid_until), frame + 500000000LL);

  // Without any verifiable ground, no partial cloud may be used to unlock.
  const int64_t next = rclcpp::Clock().now().nanoseconds() + 200000000LL;
  auto missing = finePairWithObstacles(next, next + 90000000LL, next + 100000000LL,
    next + 500000000LL, 1, {{3.2F, .01F, .15F}}, false);
  const auto rejected = harness.publish(next + 100000000LL, &missing, false);
  ASSERT_TRUE(rejected.has_status);
  EXPECT_FALSE(rejected.status.output_valid);
  EXPECT_FALSE(rejected.status.partial_output);
  EXPECT_FALSE(rejected.has_cloud);
}

TEST(TerrainFilteredNode, FineGroundDeadlineBoundsEveryDependentObstacle)
{
  FilteredTerrainHarness harness;
  ASSERT_TRUE(harness.start());
  const int64_t frame = 170000000000LL;
  const int64_t ground_expiry = frame + 150000000LL;
  auto fine = finePair(frame, frame + 90000000LL, frame + 100000000LL,
    frame + 390000000LL);
  std::vector<terrain_analysis::OutputPoint> input;
  ASSERT_TRUE(terrain_analysis::parseTimedCloud(fine.cloud, input));
  for (auto & point : input) {
    if (point.z < 0.01F) {point.source_time_ns = ground_expiry;}
  }
  terrain_analysis::buildOutputCloud(input, "odom", fine.cloud.header.stamp, fine.cloud);
  const auto result = harness.publish(frame + 100000000LL, &fine, true, false, 2.0, false);
  ASSERT_TRUE(result.has_status);
  ASSERT_TRUE(result.has_cloud);
  EXPECT_TRUE(result.status.output_valid);
  EXPECT_EQ(terrain_analysis::stampToNs(result.status.valid_until), ground_expiry);
  size_t obstacles = 0;
  for (const auto & point : result.points) {
    if (point.intensity > .10F) {
      ++obstacles;
      EXPECT_EQ(point.source_time_ns, ground_expiry);
    }
  }
  EXPECT_GT(obstacles, 0u);
}

TEST(TerrainFilteredNode, ExpiredOrMissingFineFrameFailsClosed)
{
  FilteredTerrainHarness harness;
  ASSERT_TRUE(harness.start());
  const int64_t frame_ns = 200000000000LL;
  const int64_t registered_ns = frame_ns + 300000000LL;
  // Equality is expired: consumer semantics are watermark >= valid_until.
  const auto expired = finePair(
    frame_ns, frame_ns, registered_ns, registered_ns);
  const auto rejected = harness.publish(registered_ns, &expired, false);
  ASSERT_TRUE(rejected.has_status);
  EXPECT_FALSE(rejected.status.ground_valid);
  EXPECT_FALSE(rejected.status.output_valid);
  EXPECT_EQ(rejected.status.diagnostic, "obstacle_expiry_invalid");
  EXPECT_FALSE(rejected.has_cloud);

  const int64_t missing_ns = registered_ns + 100000000LL;
  const auto missing = harness.publish(missing_ns, nullptr, false);
  ASSERT_TRUE(missing.has_status);
  EXPECT_FALSE(missing.status.ground_valid);
  EXPECT_FALSE(missing.status.output_valid);
  EXPECT_EQ(missing.status.diagnostic, "obstacle_status_unpaired");
  EXPECT_FALSE(missing.has_cloud);
}

TEST(TerrainFilteredNode, SpatialSupportUsesIndependentRawIdentities)
{
  FilteredTerrainHarness harness;
  ASSERT_TRUE(harness.start("spatial"));
  const int64_t frame_ns = 300000000000LL;
  const int64_t measurement_ns = frame_ns + 90000000LL;
  const int64_t registered_ns = frame_ns + 100000000LL;
  const int64_t expiry_ns = measurement_ns + 1000000000LL;
  const auto fine = finePairWithObstacles(
    frame_ns, measurement_ns, registered_ns, expiry_ns, 1, spatialObstacleCluster());

  const auto result = harness.publish(registered_ns, &fine, true, true);
  ASSERT_TRUE(result.has_status);
  ASSERT_TRUE(result.has_cloud);
  ASSERT_TRUE(result.has_candidates);
  EXPECT_TRUE(result.status.ground_valid);
  EXPECT_TRUE(result.status.output_valid);
  EXPECT_EQ(result.status.diagnostic, "ok");

  std::vector<SupportObservation> obstacles;
  for (const auto & candidate : result.candidates) {
    if (candidate.point.intensity > 0.10F) {
      obstacles.push_back(candidate);
    }
  }
  ASSERT_EQ(obstacles.size(), 4U);
  std::set<uint32_t> identities;
  for (const auto & obstacle : obstacles) {
    identities.insert(obstacle.point.origin.index);
    EXPECT_EQ(obstacle.state, 1U);
    EXPECT_GE(obstacle.neighbours, 3U);
    EXPECT_EQ(obstacle.frames, 1U);
    EXPECT_EQ(obstacle.point.origin.frame_ns, frame_ns);
    EXPECT_EQ(obstacle.point.origin.measurement_ns, measurement_ns);
    EXPECT_GT(obstacle.point.source_time_ns, registered_ns);
    EXPECT_LE(obstacle.point.source_time_ns, expiry_ns)
      << "support output must not extend producer or ground evidence validity";
  }
  EXPECT_EQ(identities, (std::set<uint32_t>{16U, 17U, 18U, 19U}));
}

TEST(TerrainFilteredNode, SpatialSupportRejectsSameFrameDuplicateIdentity)
{
  FilteredTerrainHarness harness;
  ASSERT_TRUE(harness.start("spatial"));
  const int64_t frame_ns = 320000000000LL;
  const int64_t measurement_ns = frame_ns + 90000000LL;
  const int64_t registered_ns = frame_ns + 100000000LL;
  const auto fine = finePairWithObstacles(
    frame_ns, measurement_ns, registered_ns, measurement_ns + 1000000000LL, 1,
    spatialObstacleCluster(), true, true, true, false, "ok", true);

  const auto result = harness.publish(registered_ns, &fine, true, true);
  ASSERT_TRUE(result.has_status);
  ASSERT_TRUE(result.has_cloud);
  ASSERT_TRUE(result.has_candidates);
  EXPECT_TRUE(result.status.output_valid);

  std::vector<SupportObservation> obstacles;
  for (const auto & candidate : result.candidates) {
    if (candidate.point.intensity > 0.10F) {
      obstacles.push_back(candidate);
    }
  }
  ASSERT_EQ(obstacles.size(), 1U)
    << "same-frame duplicate identities must not create several obstacle candidates";
  EXPECT_EQ(obstacles.front().point.origin.index, 16U);
  EXPECT_EQ(obstacles.front().neighbours, 0U);
  EXPECT_EQ(obstacles.front().state, 3U);
  EXPECT_EQ(obstacles.front().frames, 1U);
}

TEST(TerrainFilteredNode, TemporalSupportConfirmsAcrossIndependentFramesAndKeepsFiniteLease)
{
  FilteredTerrainHarness harness;
  ASSERT_TRUE(harness.start("temporal"));
  const int64_t frame_one = 340000000000LL;
  const int64_t measurement_one = frame_one + 90000000LL;
  const int64_t registered_one = frame_one + 100000000LL;
  const int64_t expiry_one = measurement_one + 1000000000LL;
  const auto first = finePairWithObstacles(
    frame_one, measurement_one, registered_one, expiry_one, 1, defaultObstacleCluster());
  const auto first_result = harness.publish(registered_one, &first, true, true);
  ASSERT_TRUE(first_result.has_status);
  ASSERT_TRUE(first_result.has_cloud);
  ASSERT_TRUE(first_result.has_candidates);
  EXPECT_TRUE(first_result.status.output_valid);

  std::vector<SupportObservation> first_obstacles;
  for (const auto & candidate : first_result.candidates) {
    if (candidate.point.intensity > 0.10F) {
      first_obstacles.push_back(candidate);
    }
  }
  ASSERT_EQ(first_obstacles.size(), 1U);
  EXPECT_EQ(first_obstacles.front().state, 3U);
  EXPECT_EQ(first_obstacles.front().frames, 1U);
  EXPECT_GT(first_obstacles.front().point.source_time_ns, registered_one);
  EXPECT_LE(first_obstacles.front().point.source_time_ns, measurement_one + 300000000LL)
    << "weak temporal evidence must use a finite lease";
  const int64_t first_lease = first_obstacles.front().point.source_time_ns;

  const int64_t frame_two = frame_one + 100000000LL;
  const int64_t measurement_two = frame_two + 90000000LL;
  const int64_t registered_two = frame_two + 100000000LL;
  const auto second = finePairWithObstacles(
    frame_two, measurement_two, registered_two, measurement_two + 1000000000LL,
    1, defaultObstacleCluster());
  const auto second_result = harness.publish(registered_two, &second, true, true);
  ASSERT_TRUE(second_result.has_status);
  ASSERT_TRUE(second_result.has_cloud);
  ASSERT_TRUE(second_result.has_candidates);
  EXPECT_TRUE(second_result.status.output_valid);

  std::vector<SupportObservation> second_obstacles;
  for (const auto & candidate : second_result.candidates) {
    if (candidate.point.intensity > 0.10F) {
      second_obstacles.push_back(candidate);
    }
  }
  ASSERT_EQ(second_obstacles.size(), 1U);
  EXPECT_EQ(second_obstacles.front().state, 2U);
  EXPECT_EQ(second_obstacles.front().frames, 2U);
  EXPECT_EQ(second_obstacles.front().point.origin.frame_ns, frame_two);
  EXPECT_GT(second_obstacles.front().point.source_time_ns, registered_two);
  EXPECT_LE(second_obstacles.front().point.source_time_ns, first_lease)
    << "confirmation must retain the earliest independent-frame deadline";
  EXPECT_EQ(terrain_analysis::stampToNs(second_result.status.valid_until),
    second_obstacles.front().point.source_time_ns);
}

TEST(TerrainFilteredNode, TemporalResetGenerationClearsVotesAndRejectsOlderGeneration)
{
  FilteredTerrainHarness harness;
  ASSERT_TRUE(harness.start("temporal"));
  const int64_t frame_one = 360000000000LL;
  const int64_t measurement_one = frame_one + 90000000LL;
  const int64_t registered_one = frame_one + 100000000LL;
  const auto first = finePairWithObstacles(
    frame_one, measurement_one, registered_one, measurement_one + 1000000000LL,
    1, defaultObstacleCluster());
  const auto first_result = harness.publish(registered_one, &first, true, true);
  ASSERT_TRUE(first_result.has_candidates);

  const int64_t frame_two = frame_one + 100000000LL;
  const int64_t measurement_two = frame_two + 90000000LL;
  const int64_t registered_two = frame_two + 100000000LL;
  const auto reset = finePairWithObstacles(
    frame_two, measurement_two, registered_two, measurement_two + 1000000000LL,
    2, defaultObstacleCluster());
  const auto reset_result = harness.publish(registered_two, &reset, true, true);
  ASSERT_TRUE(reset_result.has_status);
  ASSERT_TRUE(reset_result.has_candidates);
  EXPECT_TRUE(reset_result.status.output_valid);

  std::vector<SupportObservation> reset_obstacles;
  for (const auto & candidate : reset_result.candidates) {
    if (candidate.point.intensity > 0.10F) {
      reset_obstacles.push_back(candidate);
    }
  }
  ASSERT_EQ(reset_obstacles.size(), 1U);
  EXPECT_EQ(reset_obstacles.front().state, 3U);
  EXPECT_EQ(reset_obstacles.front().frames, 1U)
    << "a reset generation cannot inherit the prior temporal vote";

  const auto stale = finePairWithObstacles(
    frame_two + 100000000LL, measurement_two + 100000000LL,
    registered_two + 100000000LL, measurement_two + 1100000000LL,
    1, defaultObstacleCluster());
  const auto stale_result = harness.publish(
    registered_two + 100000000LL, &stale, false, false);
  ASSERT_TRUE(stale_result.has_status);
  EXPECT_FALSE(stale_result.status.ground_valid);
  EXPECT_FALSE(stale_result.status.output_valid);
  EXPECT_EQ(stale_result.status.diagnostic, "obstacle_generation_regressed");
  EXPECT_FALSE(stale_result.has_cloud);
}

TEST(TerrainFilteredNode, UnhealthyIncompleteAndHealthyEmptyFineEvidenceFailClosed)
{
  FilteredTerrainHarness harness;
  ASSERT_TRUE(harness.start());
  const int64_t frame_one = 380000000000LL;
  const int64_t measurement_one = frame_one + 90000000LL;
  const int64_t registered_one = frame_one + 100000000LL;
  const auto unhealthy = finePairWithObstacles(
    frame_one, measurement_one, registered_one, measurement_one + 1000000000LL,
    1, defaultObstacleCluster(), true, false, false, true, "producer_incomplete");
  const auto unhealthy_result = harness.publish(registered_one, &unhealthy, false, false);
  ASSERT_TRUE(unhealthy_result.has_status);
  EXPECT_FALSE(unhealthy_result.status.ground_valid);
  EXPECT_FALSE(unhealthy_result.status.output_valid);
  EXPECT_EQ(unhealthy_result.status.diagnostic, "producer_incomplete");
  EXPECT_FALSE(unhealthy_result.has_cloud);

  const int64_t frame_two = frame_one + 100000000LL;
  const int64_t measurement_two = frame_two + 90000000LL;
  const int64_t registered_two = frame_two + 100000000LL;
  const auto empty = finePairWithObstacles(
    frame_two, measurement_two, registered_two, measurement_two + 1000000000LL,
    1, {}, false, true, true, false, "ok");
  const auto empty_result = harness.publish(registered_two, &empty, false, false);
  ASSERT_TRUE(empty_result.has_status);
  EXPECT_FALSE(empty_result.status.ground_valid);
  EXPECT_FALSE(empty_result.status.output_valid);
  EXPECT_EQ(empty_result.status.diagnostic, "obstacle_cloud_empty");
  EXPECT_EQ(empty_result.status.output_points, 0U);
  EXPECT_FALSE(empty_result.has_cloud);
}

}  // namespace

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
