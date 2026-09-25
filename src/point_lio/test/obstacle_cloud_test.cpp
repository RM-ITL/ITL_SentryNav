// Copyright 2026 ITL
// Licensed under the Apache License, Version 2.0.
#include <gtest/gtest.h>

#include <cmath>
#include <cstring>
#include <limits>
#include <set>
#include <thread>
#include "rcl/time.h"

#include "obstacle_cloud.hpp"
#include "ros_time.hpp"
#include "preprocess.h"

using point_lio_obstacles::Pose;
using point_lio_obstacles::Trajectory;

TEST(ObstacleTrajectory, CorrectionIsNotSmearedIntoMechanicalMotion)
{
  Trajectory trajectory;
  trajectory.max_gap_ns = 1000000000LL;
  trajectory.history_ns = 3000000000LL;
  Pose first, before, after, final;
  before.rotation = Eigen::AngleAxisd(M_PI / 2, Eigen::Vector3d::UnitZ());
  before.translation.x() = 1.0;
  after = before;
  after.translation.x() = 10.0;
  final = after;
  final.translation.x() = 11.0;
  ASSERT_TRUE(trajectory.add(1000000000LL, first, first));
  ASSERT_TRUE(trajectory.add(2000000000LL, before, after));
  ASSERT_TRUE(trajectory.add(3000000000LL, final, final));
  Pose result;
  ASSERT_TRUE(trajectory.lookup(1500000000LL, result));
  EXPECT_NEAR(result.translation.x(), 0.5, 1e-12);
  EXPECT_NEAR((result.rotation * Eigen::Vector3d::UnitX()).x(), std::sqrt(0.5), 1e-12);
  ASSERT_TRUE(trajectory.lookup(2000000000LL, result));
  EXPECT_NEAR(result.translation.x(), 10.0, 1e-12);
  ASSERT_TRUE(trajectory.lookup(2500000000LL, result));
  EXPECT_NEAR(result.translation.x(), 10.5, 1e-12);
}

TEST(ObstacleTrajectory, KnownMovingSensorRecoversStaticWorldPoints)
{
  Trajectory trajectory;
  const int64_t epoch = 1000000000LL;
  const auto motion = [](double seconds) {
      Pose pose;
      pose.rotation = Eigen::AngleAxisd(seconds * 2.0, Eigen::Vector3d::UnitZ());
      pose.translation = Eigen::Vector3d(seconds * 0.4, -seconds * 0.2, 0.52);
      return pose;
    };
  for (int i = 0; i <= 20; ++i) {
    const Pose pose = motion(i * 0.005);
    ASSERT_TRUE(trajectory.add(epoch + i * 5000000LL, pose, pose));
  }
  const Eigen::Vector3d world(1.7, -0.2, 0.15);
  for (int i = 0; i <= 1000; ++i) {
    const double t = i * 0.0001;
    const Pose truth = motion(t);
    const Eigen::Vector3d measured = truth.rotation.conjugate() * (world - truth.translation);
    Pose estimated;
    ASSERT_TRUE(trajectory.lookup(epoch + i * 100000LL, estimated));
    const Eigen::Vector3d recovered = estimated.rotation * measured + estimated.translation;
    EXPECT_LT((recovered - world).norm(), 0.0001);  // 0.1 mm software tolerance.
  }
}

TEST(ObstacleTrajectory, MissingTailAndDiscontinuityAreNotExtrapolated)
{
  Trajectory trajectory;
  Pose pose, result;
  ASSERT_TRUE(trajectory.add(1000000000, pose, pose));
  EXPECT_FALSE(trajectory.lookup(1001000000, result));
  ASSERT_TRUE(trajectory.add(1005000000, pose, pose));
  EXPECT_TRUE(trajectory.lookup(1001000000, result));
  EXPECT_FALSE(trajectory.lookup(999999999, result));
  ASSERT_TRUE(trajectory.add(1100000000, pose, pose));
  EXPECT_FALSE(trajectory.lookup(1050000000, result));
  EXPECT_FALSE(trajectory.add(1099999999, pose, pose));
}

TEST(ObstacleTrajectory, LongPredictionRequiresMatchingDynamicsAndRightPrior)
{
  Trajectory trajectory;
  Pose left;
  left.velocity = Eigen::Vector3d(0.4, 0.2, 0.0);
  left.angular_velocity = Eigen::Vector3d(0.0, 0.0, 2.0);
  ASSERT_TRUE(trajectory.add(1000000000LL, left, left));
  Pose prior = left;
  prior.translation += left.velocity * 0.03;
  prior.rotation = Eigen::AngleAxisd(0.06, Eigen::Vector3d::UnitZ());
  Pose corrected = prior;
  corrected.translation.x() += 0.1;
  ASSERT_TRUE(trajectory.addPrediction(1030000000LL, prior, corrected));
  Pose midpoint;
  ASSERT_TRUE(trajectory.lookup(1010000000LL, midpoint));
  EXPECT_NEAR(midpoint.translation.x(), 0.004, 1e-10);
  EXPECT_NEAR(midpoint.rotation.angularDistance(Eigen::Quaterniond(
    Eigen::AngleAxisd(0.02, Eigen::Vector3d::UnitZ()))), 0.0, 1e-10);
  EXPECT_EQ(trajectory.verified_prediction_segments, 1u);
  Pose unmatched = corrected;
  unmatched.translation.y() += 0.4;
  ASSERT_TRUE(trajectory.addPrediction(1060000000LL, unmatched, unmatched));
  EXPECT_FALSE(trajectory.lookup(1040000000LL, midpoint));
}

TEST(ObstaclePreprocess, FineExtractionPreservesLioSamplesAndRawIdentities)
{
  Preprocess preprocess;
  preprocess.N_SCANS = 4;
  preprocess.blind = 0.2;
  preprocess.det_range = 20.0;
  preprocess.set_mid360_tag_filter("strict");
  auto msg = std::make_shared<livox_ros_driver2::msg::CustomMsg>();
  msg->header.stamp.sec = 12;
  msg->timebase = 12000000000ULL;
  msg->point_num = 24;
  msg->points.resize(24);
  for (size_t i = 0; i < msg->points.size(); ++i) {
    auto & p = msg->points[i];
    p.x = 1.0 + 0.01 * i;
    p.y = 0.2; p.z = -0.3;
    p.reflectivity = i;
    p.line = i % 4;
    p.offset_time = 1000000U * i;
  }
  msg->points[5].tag = 2;
  msg->points[7].line = 9;
  msg->points[11].x = msg->points[11].y = msg->points[11].z = 0.01;
  for (const int stride : {1, 3, 7}) {
    preprocess.point_filter_num = stride;
    PointCloudXYZI::Ptr before(new PointCloudXYZI), after(new PointCloudXYZI);
    preprocess.process(msg, before);
    const auto fine = preprocess.extract_obstacles(*msg);
    ASSERT_TRUE(fine->valid);
    ASSERT_EQ(fine->points.size(), 21u);
    std::set<uint32_t> identities;
    for (const auto & point : fine->points) {
      identities.insert(point.source.index);
      EXPECT_EQ(point.source.frame_ns, 12000000000LL);
      EXPECT_EQ(point.source.measurement_ns, 12000000000LL + point.source.index * 1000000LL);
      EXPECT_FLOAT_EQ(point.x, msg->points[point.source.index].x);
    }
    EXPECT_EQ(identities.size(), fine->points.size());
    EXPECT_EQ(identities.count(0), 1u);  // independent branch includes valid raw point zero.
    EXPECT_EQ(identities.count(5) + identities.count(7) + identities.count(11), 0u);
    preprocess.process(msg, after);
    ASSERT_EQ(before->size(), after->size());
    for (size_t i = 0; i < before->size(); ++i) {
      const auto & a = before->points[i];
      const auto & b = after->points[i];
      const float lhs[] = {a.x, a.y, a.z, a.intensity, a.curvature};
      const float rhs[] = {b.x, b.y, b.z, b.intensity, b.curvature};
      EXPECT_EQ(std::memcmp(lhs, rhs, sizeof(lhs)), 0);
    }
  }
}

TEST(ObstaclePreprocess, FineCandidateSetAppliesRawFiltersBeforeTerrainHeight)
{
  Preprocess preprocess;
  preprocess.N_SCANS = 4;
  preprocess.blind = 0.5;
  preprocess.det_range = 2.0;
  preprocess.set_mid360_tag_filter("strict");
  preprocess.set_self_filter(
    true,
    {0.70, -0.10, -0.40, 0.90, 0.10, 0.10},
    {1.20, 0.00, 0.12, -0.40, 0.10},
    rclcpp::get_logger("obstacle_candidate_set_test"));

  livox_ros_driver2::msg::CustomMsg msg;
  msg.header.stamp.sec = 20;
  msg.timebase = 20000000000ULL;
  msg.points.resize(11);
  msg.point_num = msg.points.size();
  for (size_t i = 0; i < msg.points.size(); ++i) {
    auto & point = msg.points[i];
    point.x = 1.0F;
    point.y = 0.3F;
    point.z = -0.2F;
    point.reflectivity = static_cast<uint8_t>(10 + i);
    point.line = 0;
    point.tag = 0;
    point.offset_time = static_cast<uint32_t>(i * 1000000U);
  }

  // Kept: ground-like raw geometry is intentionally retained here.  Ground
  // height is defined only after per-point registration in terrain_analysis.
  msg.points[0].x = 0.6F;
  msg.points[0].y = 0.0F;
  msg.points[0].z = -1.5F;
  msg.points[1].x = 1.0F;   // ordinary valid candidate
  msg.points[2].tag = 2;    // strict MID360 quality rejection
  msg.points[3].line = 4;   // outside configured scan lines
  msg.points[4].x = std::numeric_limits<float>::quiet_NaN();
  msg.points[5].x = 0.1F; msg.points[5].y = 0.0F; msg.points[5].z = 0.0F;  // blind
  msg.points[6].x = 2.1F; msg.points[6].y = 0.0F; msg.points[6].z = 0.0F;  // range
  msg.points[7].x = 0.8F; msg.points[7].y = 0.0F; msg.points[7].z = -0.2F; // box
  msg.points[8].x = 1.2F; msg.points[8].y = 0.0F; msg.points[8].z = -0.2F; // cylinder
  msg.points[9].x = 1.7F; msg.points[9].y = 0.2F; msg.points[9].z = -0.2F;
  msg.points[10].y = std::numeric_limits<float>::infinity();

  const std::set<uint32_t> expected{0U, 1U, 9U};
  for (const int lio_stride : {1, 4, 9}) {
    preprocess.point_filter_num = lio_stride;
    const auto frame = preprocess.extract_obstacles(msg);
    ASSERT_TRUE(frame->valid);
    std::set<uint32_t> actual;
    for (const auto & point : frame->points) {
      actual.insert(point.source.index);
    }
    EXPECT_EQ(actual, expected) << "fine candidates must be independent of LIO stride";
    ASSERT_EQ(frame->points.size(), expected.size());
    EXPECT_FLOAT_EQ(frame->points.front().z, -1.5F);
  }
}

TEST(ObstaclePreprocess, InvalidRawSpanClearsEarlierCandidates)
{
  Preprocess preprocess;
  preprocess.N_SCANS = 4;
  livox_ros_driver2::msg::CustomMsg msg;
  msg.header.stamp.sec = 12;
  msg.timebase = 12000000000ULL;
  msg.points.resize(2);
  msg.point_num = msg.points.size();
  for (auto & point : msg.points) {
    point.x = 1.0F;
    point.line = 0;
    point.tag = 0;
  }
  msg.points[1].offset_time = 200000001U;

  const auto frame = preprocess.extract_obstacles(msg);
  EXPECT_FALSE(frame->valid);
  EXPECT_EQ(frame->diagnostic, "raw_time_span_exceeded");
  EXPECT_TRUE(frame->points.empty());
}

TEST(ObstaclePreprocess, InvalidRawTimebaseDoesNotProducePartialFineCloud)
{
  Preprocess preprocess;
  livox_ros_driver2::msg::CustomMsg msg;
  msg.header.stamp.sec = 12;
  msg.timebase = 13;
  const auto frame = preprocess.extract_obstacles(msg);
  EXPECT_FALSE(frame->valid);
  EXPECT_TRUE(frame->points.empty());
}

TEST(ObstacleBranch, UnixEpochIntervalMatchesPrimaryCloudStampExactly)
{
  rclcpp::init(0, nullptr);
  auto node = std::make_shared<rclcpp::Node>("fine_stamp_pairing_test");
  point_lio_obstacles::Branch branch(node, 0.2, 0.3);
  const int64_t epoch = 1789277768000000000LL;
  for (int i = 0; i < 10; ++i) {
    auto frame = std::make_shared<point_lio_obstacles::Frame>();
    frame->frame_ns = epoch + i * 100000000LL;
    const double start = frame->frame_ns * 1e-9;
    const double end = start + 0.099317;
    // This is the very conversion used for primary cloud and odometry headers.
    const auto primary_stamp = get_ros_time(end);
    ASSERT_NE(static_cast<int64_t>(std::llround(end * 1e9)), primary_stamp.nanoseconds());
    branch.reset("next_sample");
    branch.submit(frame, start, primary_stamp);
    EXPECT_EQ(frame->interval_start_ns, frame->frame_ns);
    EXPECT_EQ(frame->interval_end_ns, primary_stamp.nanoseconds());
  }
  rclcpp::shutdown();
}

TEST(ObstacleBranch, RegressedAnchorClosesEveryPendingSourceAndRecoveryUsesNewGeneration)
{
  rclcpp::init(0, nullptr);
  auto node = std::make_shared<rclcpp::Node>("fine_reset_test", "/fine_reset_test",
    rclcpp::NodeOptions().use_intra_process_comms(true));
  struct ShutdownOnExit {~ShutdownOnExit() {rclcpp::shutdown();}} shutdown_on_exit;
  auto * clock = node->get_clock()->get_clock_handle();
  ASSERT_EQ(rcl_enable_ros_time_override(clock), RCL_RET_OK);
  ASSERT_EQ(rcl_set_ros_time_override(clock, 1300000000LL), RCL_RET_OK);
  std::vector<sentry_interfaces::msg::ObstacleCloudStatus> statuses;
  std::vector<sensor_msgs::msg::PointCloud2> clouds;
  auto status_sub = node->create_subscription<sentry_interfaces::msg::ObstacleCloudStatus>(
    "obstacle_cloud_status", 100,
    [&](sentry_interfaces::msg::ObstacleCloudStatus::ConstSharedPtr m) {statuses.push_back(*m);});
  auto cloud_sub = node->create_subscription<sensor_msgs::msg::PointCloud2>(
    "cloud_registered_obstacles", 10,
    [&](sensor_msgs::msg::PointCloud2::ConstSharedPtr m) {clouds.push_back(*m);});
  point_lio_obstacles::Branch branch(node, 0.2, 0.3);
  const auto make_frame = [](int64_t start) {
      auto frame = std::make_shared<point_lio_obstacles::Frame>();
      frame->frame_ns = start;
      frame->oldest_ns = frame->newest_ns = start + 50000000LL;
      sentry_interfaces::ProvenancePoint point;
      point.x = 1.0F;
      point.source.frame_ns = point.source.interval_ns = start;
      point.source.measurement_ns = frame->newest_ns;
      point.source.index = 3;
      frame->points.push_back(point);
      return frame;
    };
  Pose pose;
  branch.record(1.1, pose, pose);
  for (const int64_t start : {1000000000LL, 1100000000LL}) {
    branch.submit(make_frame(start), start * 1e-9, rclcpp::Time(start + 99000000LL));
  }
  branch.record(1.09999, pose, pose, true);  // Actual inter-frame overlap, no tolerance.
  const auto status_deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(100);
  while (statuses.size() < 2 && std::chrono::steady_clock::now() < status_deadline) {
    rclcpp::spin_some(node);
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }
  ASSERT_EQ(statuses.size(), 2u);
  for (size_t i = 0; i < statuses.size(); ++i) {
    const auto & status = statuses[i];
    EXPECT_EQ(rclcpp::Time(status.interval_start).nanoseconds(), 1000000000LL + i * 100000000LL);
    EXPECT_EQ(rclcpp::Time(status.interval_end).nanoseconds(), 1099000000LL + i * 100000000LL);
    EXPECT_EQ(status.reset_generation, 0u);
    EXPECT_EQ(status.dropped_frames, i + 1);
    EXPECT_EQ(status.diagnostic, "trajectory_time_regressed");
    EXPECT_FALSE(status.complete);
    EXPECT_FALSE(status.healthy);
  }
  EXPECT_TRUE(clouds.empty());
  EXPECT_TRUE(branch.trajectory.anchors.empty());
  branch.pump();  // A reset heartbeat must not impersonate either source interval.
  rclcpp::spin_some(node);
  for (size_t i = 2; i < statuses.size(); ++i) {
    EXPECT_EQ(rclcpp::Time(statuses[i].interval_start).nanoseconds(), 0);
    EXPECT_EQ(rclcpp::Time(statuses[i].interval_end).nanoseconds(), 0);
  }
  auto recovered = make_frame(1200000000LL);
  branch.submit(recovered, 1.2, rclcpp::Time(1299000000LL));
  branch.record(1.25, pose, pose);
  branch.pump();
  rclcpp::spin_some(node);
  ASSERT_EQ(clouds.size(), 1u);
  ASSERT_TRUE(statuses.back().healthy);
  EXPECT_EQ(statuses.back().reset_generation, 1u);
  EXPECT_EQ(statuses.back().dropped_frames, 2u);
  EXPECT_EQ(rclcpp::Time(statuses.back().interval_start).nanoseconds(), 1200000000LL);
}

TEST(ObstacleBranch, TailWaitPublishesAllPointsAndMissingTrajectoryNeverPublishesAPartialCloud)
{
  rclcpp::init(0, nullptr);
  auto node = std::make_shared<rclcpp::Node>("fine_branch_test", "/fine_branch_test",
    rclcpp::NodeOptions().use_intra_process_comms(true).parameter_overrides(
      {rclcpp::Parameter("debug.obstacle_rays", true)}));
  auto * clock = node->get_clock()->get_clock_handle();
  ASSERT_EQ(rcl_enable_ros_time_override(clock), RCL_RET_OK);
  ASSERT_EQ(rcl_set_ros_time_override(clock, 1200000000LL), RCL_RET_OK);
  std::vector<sensor_msgs::msg::PointCloud2> clouds;
  std::vector<sentry_interfaces::msg::ObstacleCloudStatus> statuses;
  auto subscription = node->create_subscription<sensor_msgs::msg::PointCloud2>(
    "cloud_registered_obstacles", 10,
    [&](sensor_msgs::msg::PointCloud2::ConstSharedPtr msg) {clouds.push_back(*msg);});
  auto status_subscription = node->create_subscription<sentry_interfaces::msg::ObstacleCloudStatus>(
    "obstacle_cloud_status", 10,
    [&](sentry_interfaces::msg::ObstacleCloudStatus::ConstSharedPtr msg) {statuses.push_back(*msg);});
  auto wait_for_status = [&](size_t begin, const char * diagnostic) {
      const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(100);
      while (std::chrono::steady_clock::now() < deadline) {
        rclcpp::spin_some(node);
        for (size_t i = begin; i < statuses.size(); ++i) {
          if (statuses[i].diagnostic == diagnostic) {return static_cast<int>(i);}
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
      }
      return -1;
    };
  std::vector<sensor_msgs::msg::PointCloud2> rays;
  auto rays_subscription = node->create_subscription<sensor_msgs::msg::PointCloud2>(
    "cloud_registered_obstacle_rays", 10,
    [&](sensor_msgs::msg::PointCloud2::ConstSharedPtr msg) {rays.push_back(*msg);});
  point_lio_obstacles::Branch branch(node, 0.001, 0.3);
  branch.lidar_in_imu.translation = Eigen::Vector3d(.1, .2, .3);
  branch.trajectory.max_gap_ns = 100000000LL;
  Pose pose;
  ASSERT_TRUE(branch.trajectory.add(1040000000LL, pose, pose));
  ASSERT_TRUE(branch.trajectory.add(1090000000LL, pose, pose));
  auto frame = std::make_shared<point_lio_obstacles::Frame>();
  frame->frame_ns = 1000000000LL;
  frame->oldest_ns = 1050000000LL;
  frame->newest_ns = 1100000000LL;
  for (int i = 0; i < 2; ++i) {
    sentry_interfaces::ProvenancePoint point;
    point.x = 2.0;
    point.source.frame_ns = frame->frame_ns;
    point.source.measurement_ns = 1050000000LL + i * 50000000LL;
    point.source.index = i;
    frame->points.push_back(point);
  }
  branch.submit(frame, 1.0, get_ros_time(1.09));  // Fine tail is later than the unchanged LIO end.
  branch.pump();
  rclcpp::spin_some(node);
  EXPECT_TRUE(clouds.empty());
  Pose moved = pose;
  moved.translation = Eigen::Vector3d(.4, .5, .6);
  moved.rotation = Eigen::Quaterniond(Eigen::AngleAxisd(M_PI / 2, Eigen::Vector3d::UnitZ()));
  ASSERT_TRUE(branch.trajectory.add(1100000000LL, moved, moved));
  branch.pump();
  rclcpp::spin_some(node);
  ASSERT_EQ(clouds.size(), 1u);
  EXPECT_EQ(clouds.back().width, 2u);
  EXPECT_TRUE(statuses.back().healthy);
  ASSERT_EQ(rays.size(), 1u);
  EXPECT_EQ(clouds.front().point_step, 56u);
  EXPECT_EQ(rays.front().point_step, 68u);
  for (size_t i = 0; i < 2; ++i) {
    const auto * point = rays.front().data.data() + 68 * i;
    EXPECT_EQ(std::memcmp(point, clouds.front().data.data() + 56 * i, 56), 0);
    float origin[3];
    std::memcpy(origin, point + 56, 12);
    const Eigen::Vector3d expected = i == 0 ? branch.lidar_in_imu.translation :
      moved.rotation * branch.lidar_in_imu.translation + moved.translation;
    for (size_t axis = 0; axis < 3; ++axis) {
      EXPECT_NEAR(origin[axis], expected[axis], 1e-6);
    }
  }

  auto uncovered = std::make_shared<point_lio_obstacles::Frame>(*frame);
  uncovered->frame_ns = 1150000000LL;
  uncovered->newest_ns = 1190000000LL;
  uncovered->points.back().source.measurement_ns = 1190000000LL;
  branch.submit(uncovered, 1.15, get_ros_time(1.18));
  std::this_thread::sleep_for(std::chrono::milliseconds(3));
  const size_t tail_status_begin = statuses.size();
  branch.pump();
  const int tail_status = wait_for_status(tail_status_begin, "trajectory_uncovered_tail");
  ASSERT_GE(tail_status, 0);
  EXPECT_EQ(clouds.size(), 1u);
  EXPECT_EQ(statuses[tail_status].missing_trajectory_points, 1u);
  EXPECT_FALSE(statuses[tail_status].healthy);
  EXPECT_FALSE(statuses[tail_status].complete);

  branch.reset("test_start_reset");
  ASSERT_TRUE(branch.trajectory.add(1250000000LL, pose, pose));
  ASSERT_TRUE(branch.trajectory.add(1300000000LL, pose, pose));
  auto uncovered_start = std::make_shared<point_lio_obstacles::Frame>(*frame);
  uncovered_start->frame_ns = 1200000000LL;
  uncovered_start->oldest_ns = 1200000000LL;
  uncovered_start->newest_ns = 1210000000LL;
  for (size_t i = 0; i < uncovered_start->points.size(); ++i) {
    auto & point = uncovered_start->points[i];
    point.source.frame_ns = uncovered_start->frame_ns;
    point.source.measurement_ns = uncovered_start->oldest_ns + i * 10000000LL;
  }
  ASSERT_EQ(rcl_set_ros_time_override(clock, 1300000000LL), RCL_RET_OK);
  branch.submit(uncovered_start, 1.2, get_ros_time(1.21));
  std::this_thread::sleep_for(std::chrono::milliseconds(3));
  const size_t start_status_begin = statuses.size();
  branch.pump();
  const int start_status = wait_for_status(start_status_begin, "trajectory_uncovered_start");
  ASSERT_GE(start_status, 0);
  EXPECT_EQ(clouds.size(), 1u);
  EXPECT_EQ(statuses[start_status].missing_trajectory_points, 2u);
  EXPECT_FALSE(statuses[start_status].complete);

  branch.reset("test_uninitialized_reset");
  auto uninitialized = std::make_shared<point_lio_obstacles::Frame>(*frame);
  uninitialized->frame_ns = 1300000000LL;
  uninitialized->oldest_ns = 1300000000LL;
  uninitialized->newest_ns = 1310000000LL;
  for (auto & point : uninitialized->points) {
    point.source.frame_ns = uninitialized->frame_ns;
    point.source.measurement_ns = uninitialized->newest_ns;
  }
  ASSERT_EQ(rcl_set_ros_time_override(clock, 1400000000LL), RCL_RET_OK);
  branch.submit(uninitialized, 1.3, get_ros_time(1.31));
  std::this_thread::sleep_for(std::chrono::milliseconds(3));
  const size_t uninitialized_status_begin = statuses.size();
  branch.pump();
  const int uninitialized_status = wait_for_status(
    uninitialized_status_begin, "trajectory_not_initialized");
  ASSERT_GE(uninitialized_status, 0);
  EXPECT_EQ(clouds.size(), 1u);
  EXPECT_EQ(statuses[uninitialized_status].missing_trajectory_points, 2u);
  EXPECT_FALSE(statuses[uninitialized_status].complete);
  rclcpp::shutdown();
}
