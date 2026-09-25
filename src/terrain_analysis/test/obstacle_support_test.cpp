// Copyright 2026 ITL
// Licensed under the Apache License, Version 2.0.

#include <gtest/gtest.h>

#include <algorithm>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "terrain_analysis/obstacle_support.hpp"

namespace
{

rclcpp::Node::SharedPtr supportParameterNode(
  const std::vector<rclcpp::Parameter> & overrides)
{
  static int sequence = 0;
  if (!rclcpp::ok()) {
    int argc = 0;
    char ** argv = nullptr;
    rclcpp::init(argc, argv);
  }
  rclcpp::NodeOptions options;
  options.parameter_overrides(overrides);
  return rclcpp::Node::make_shared(
    "obstacle_support_parameter_test_" + std::to_string(++sequence), options);
}

template<typename T>
void expectInvalidSupportParameter(const std::string & name, const T & value)
{
  auto node = supportParameterNode({
      rclcpp::Parameter("obstacle_support_mode", "spatial"),
      rclcpp::Parameter(name, value)});
  terrain_analysis::ObstacleSupport support;
  EXPECT_THROW(support.configure(node, 0.05, false, true), std::invalid_argument);
}

terrain_analysis::OutputPoint Point(
  float x, float y, float z, int64_t frame_ns, uint32_t index,
  int64_t measurement_ns = 0, int64_t expiry_ns = 0, uint32_t generation = 1)
{
  terrain_analysis::OutputPoint point;
  point.x = x;
  point.y = y;
  point.z = z;
  point.intensity = z;
  point.origin.frame_ns = frame_ns;
  point.origin.measurement_ns = measurement_ns > 0 ? measurement_ns : frame_ns;
  point.origin.index = index;
  point.origin.generation = generation;
  point.source_time_ns = expiry_ns > 0 ? expiry_ns : frame_ns + 1000000000LL;
  return point;
}

terrain_analysis::ObstacleSupport Support(const std::string & mode)
{
  terrain_analysis::ObstacleSupport support;
  support.mode = mode;
  support.leaf = 0.05;
  support.radius = 0.08;
  support.association_radius = 0.12;
  support.obstacle_height = 0.05;
  support.min_points = 3;
  support.min_frames = 2;
  support.window_ns = 300000000;
  support.weak_lease_ns = 300000000;
  return support;
}

TEST(ObstacleSupportParameters, InvalidModesAndIdentityBasisFailClosed)
{
  auto invalid_mode = supportParameterNode({
      rclcpp::Parameter("obstacle_support_mode", "unsupported")});
  terrain_analysis::ObstacleSupport support;
  EXPECT_THROW(support.configure(invalid_mode, 0.05, true), std::invalid_argument);

  auto missing_basis = supportParameterNode({
      rclcpp::Parameter("obstacle_support_mode", "spatial")});
  EXPECT_THROW(support.configure(missing_basis, 0.05, false, false), std::invalid_argument);
}

TEST(ObstacleSupportParameters, InvalidNumericLimitsAreRejected)
{
  expectInvalidSupportParameter("obstacle_support_radius", 0.004);
  expectInvalidSupportParameter("obstacle_support_radius", 0.501);
  expectInvalidSupportParameter("obstacle_association_radius", 0.049);
  expectInvalidSupportParameter("obstacle_association_radius", 0.501);
  expectInvalidSupportParameter("obstacle_support_far_radius", 0.004);
  expectInvalidSupportParameter("obstacle_support_far_radius", 0.501);
  expectInvalidSupportParameter("obstacle_association_far_radius", 0.049);
  expectInvalidSupportParameter("obstacle_association_far_radius", 0.501);
  expectInvalidSupportParameter("obstacle_support_min_points", 0);
  expectInvalidSupportParameter("obstacle_support_min_points", 33);
  expectInvalidSupportParameter("obstacle_support_far_min_points", 0);
  expectInvalidSupportParameter("obstacle_support_min_frames", 0);
  expectInvalidSupportParameter("obstacle_support_min_frames", 9);
  expectInvalidSupportParameter("obstacle_support_window", 0.0);
  expectInvalidSupportParameter("obstacle_support_window", 1.01);
  expectInvalidSupportParameter("obstacle_weak_lease", 0.299);
  expectInvalidSupportParameter("obstacle_weak_lease", 1.01);
  expectInvalidSupportParameter("obstacle_support_near_range", -0.01);
  expectInvalidSupportParameter("obstacle_support_near_range", 50.01);
  expectInvalidSupportParameter("obstacle_support_far_range", 0.0);
  expectInvalidSupportParameter("obstacle_clearance_radius", 0.049);
  expectInvalidSupportParameter("obstacle_clearance_radius", 1.01);
  expectInvalidSupportParameter("obstacle_clearance_min_points", 0);
  expectInvalidSupportParameter("obstacle_clearance_min_points", 65);
  expectInvalidSupportParameter("obstacle_support_max_points", 0);
  expectInvalidSupportParameter("obstacle_support_max_points", 100001);
  expectInvalidSupportParameter("obstacle_support_max_tracks", 0);
  expectInvalidSupportParameter("obstacle_support_max_tracks", 65537);
  expectInvalidSupportParameter("obstacle_support_max_neighbour_work", 0);
  expectInvalidSupportParameter("obstacle_support_max_neighbour_work", 100001);

  auto invalid_order = supportParameterNode({
      rclcpp::Parameter("obstacle_support_mode", "spatial"),
      rclcpp::Parameter("obstacle_support_near_range", 5.0),
      rclcpp::Parameter("obstacle_support_far_range", 5.0)});
  terrain_analysis::ObstacleSupport ordered;
  EXPECT_THROW(ordered.configure(invalid_order, 0.05, false, true), std::invalid_argument);
}

TEST(ObstacleSupportParameters, BoundaryValuesAndDistanceInterpolationAreAccepted)
{
  auto node = supportParameterNode({
      rclcpp::Parameter("obstacle_support_mode", "spatial"),
      rclcpp::Parameter("obstacle_support_radius", 0.005),
      rclcpp::Parameter("obstacle_association_radius", 0.005),
      rclcpp::Parameter("obstacle_support_min_points", 1),
      rclcpp::Parameter("obstacle_support_min_frames", 1),
      rclcpp::Parameter("obstacle_support_window", 1.0),
      rclcpp::Parameter("obstacle_weak_lease", 0.3),
      rclcpp::Parameter("obstacle_support_distance_adaptation", true),
      rclcpp::Parameter("obstacle_support_near_range", 50.0),
      rclcpp::Parameter("obstacle_support_far_range", 100.0),
      rclcpp::Parameter("obstacle_support_far_radius", 0.005),
      rclcpp::Parameter("obstacle_association_far_radius", 0.005),
      rclcpp::Parameter("obstacle_support_far_min_points", 1),
      rclcpp::Parameter("obstacle_clearance_radius", 0.05),
      rclcpp::Parameter("obstacle_clearance_min_points", 1),
      rclcpp::Parameter("obstacle_support_max_points", 1),
      rclcpp::Parameter("obstacle_support_max_tracks", 1),
      rclcpp::Parameter("obstacle_support_max_neighbour_work", 1)});
  terrain_analysis::ObstacleSupport support;
  EXPECT_NO_THROW(support.configure(node, 0.005, false, true));
  EXPECT_EQ(support.max_points, 1U);
  EXPECT_EQ(support.max_tracks, 1U);
  EXPECT_EQ(support.max_neighbour_work, 1U);

  support.radius = 0.05;
  support.association_radius = 0.10;
  support.min_points = 2;
  support.far_radius = 0.15;
  support.far_association_radius = 0.30;
  support.far_min_points = 6;
  support.adaptation_near_range = 2.0;
  support.adaptation_far_range = 10.0;
  support.distance_adaptation = true;
  const auto near = Point(2.0F, 0.0F, 0.15F, 1000000000LL, 1);
  const auto middle = Point(6.0F, 0.0F, 0.15F, 1000000000LL, 2);
  const auto far = Point(10.0F, 0.0F, 0.15F, 1000000000LL, 3);
  EXPECT_DOUBLE_EQ(support.supportRadiusFor(near), 0.05);
  EXPECT_DOUBLE_EQ(support.associationRadiusFor(near), 0.10);
  EXPECT_EQ(support.supportPointsFor(near), 2);
  EXPECT_NEAR(support.supportRadiusFor(middle), 0.10, 1e-12);
  EXPECT_NEAR(support.associationRadiusFor(middle), 0.20, 1e-12);
  EXPECT_EQ(support.supportPointsFor(middle), 4);
  EXPECT_DOUBLE_EQ(support.supportRadiusFor(far), 0.15);
  EXPECT_DOUBLE_EQ(support.associationRadiusFor(far), 0.30);
  EXPECT_EQ(support.supportPointsFor(far), 6);

  support.distance_adaptation = false;
  EXPECT_DOUBLE_EQ(support.supportRadiusFor(far, 100.0, 100.0), support.radius);
  EXPECT_DOUBLE_EQ(support.associationRadiusFor(far, 100.0, 100.0), support.association_radius);
  EXPECT_EQ(support.supportPointsFor(far, 100.0, 100.0), support.min_points);
}
TEST(ObstacleSupportC1, RepresentativeIsAnActualMeasurement)
{
  auto support = Support("representative");
  const std::vector<terrain_analysis::OutputPoint> input = {
    Point(1.00F, 0.00F, 0.15F, 1000000000LL, 1),
    Point(1.04F, 0.00F, 0.15F, 1000000000LL, 2),
    Point(1.02F, 0.00F, 0.15F, 1000000000LL, 3),
  };

  const auto result = support.process(input, 1000000000LL, 1000000000LL);
  ASSERT_EQ(result.points.size(), 1U);
  const auto & selected = result.points.front();
  EXPECT_TRUE(selected.x == 1.00F || selected.x == 1.02F || selected.x == 1.04F);
  EXPECT_NE(selected.origin.index, sentry_interfaces::no_point_identity);
  EXPECT_EQ(result.decisions.size(), 1U);
}

TEST(ObstacleSupportC2, SameFrameDuplicatesDoNotCreateSpatialSupport)
{
  auto support = Support("spatial");
  const std::vector<terrain_analysis::OutputPoint> input = {
    Point(1.00F, 0.00F, 0.15F, 1000000000LL, 1),
    Point(1.01F, 0.00F, 0.15F, 1000000000LL, 2),
    Point(1.02F, 0.00F, 0.15F, 1000000000LL, 3),
    Point(1.03F, 0.00F, 0.15F, 1000000000LL, 4),
  };

  const auto result = support.process(input, 1000000000LL, 1000000000LL);
  ASSERT_EQ(result.points.size(), 1U);
  ASSERT_EQ(result.decisions.size(), 1U);
  EXPECT_EQ(result.decisions.front().neighbours, 3U);
  EXPECT_EQ(result.decisions.front().state, 1U);

  // A second observation in another frame is not required for C2.
  const auto second = support.process(
    {Point(1.01F, 0.00F, 0.15F, 1100000000LL, 4)}, 1100000000LL, 1100000000LL);
  ASSERT_EQ(second.points.size(), 1U);
  EXPECT_EQ(second.decisions.front().state, 3U);
}

TEST(ObstacleSupportC2, GroundMeasurementsCannotSatisfyObstacleSupport)
{
  auto support = Support("spatial");
  const int64_t frame = 1000000000LL;
  const std::vector<terrain_analysis::OutputPoint> input = {
    Point(1.00F, 0.00F, 0.06F, frame, 1),  // obstacle candidate
    Point(1.01F, 0.00F, 0.04F, frame, 2),  // geometrically close, but ground
    Point(0.99F, 0.01F, 0.04F, frame, 3),
    Point(1.00F, -0.01F, 0.04F, frame, 4),
    Point(1.02F, 0.01F, 0.04F, frame, 5),
  };

  const auto result = support.process(input, frame, frame);
  ASSERT_TRUE(result.available);
  const auto decision = std::find_if(
    result.decisions.begin(), result.decisions.end(),
    [](const terrain_analysis::SupportDecision & value) {
      return value.point.origin.index == 1U;
    });
  ASSERT_NE(decision, result.decisions.end());
  EXPECT_EQ(decision->neighbours, 0U);
  EXPECT_EQ(decision->state, 3U);  // weak evidence remains a temporary obstacle.
}

TEST(ObstacleSupportC2, RepeatedIdentityCannotCreateSpatialSupport)
{
  auto support = Support("spatial");
  auto repeated = Point(1.00F, 0.00F, 0.15F, 1000000000LL, 7);

  const auto result = support.process(
    {repeated, repeated, repeated, repeated}, 1000000000LL, 1000000000LL);
  ASSERT_TRUE(result.available);
  ASSERT_EQ(result.decisions.size(), 1U);
  EXPECT_EQ(result.decisions.front().neighbours, 0U);
  EXPECT_EQ(result.decisions.front().state, 3U);
}

TEST(ObstacleSupportC3, HistoricalGeometryNeedsFreshCoverageAndIsNotRepublished)
{
  auto support = Support("temporal");
  support.ground_min_points = 1;
  const int64_t old_frame = 1000000000LL;
  const int64_t current_frame = 1100000000LL;
  const std::vector<terrain_analysis::OutputPoint> input = {
    Point(1.00F, 0.00F, 0.15F, old_frame, 1),
    Point(1.01F, 0.00F, 0.01F, current_frame, 2),
  };

  const auto result = support.process(input, current_frame, current_frame);
  ASSERT_TRUE(result.available);
  ASSERT_EQ(result.decisions.size(), 1U);
  EXPECT_EQ(result.decisions.front().state, 5U);
  EXPECT_TRUE(std::none_of(
    result.points.begin(), result.points.end(),
    [&](const terrain_analysis::OutputPoint & point) {
      return point.origin.frame_ns == old_frame && point.intensity >= support.obstacle_height;
    }));
}

TEST(ObstacleSupportC3, WeakCandidateNeedsIndependentFramesAndKeepsFiniteLease)
{
  auto support = Support("temporal");
  support.min_points = 3;
  support.min_frames = 2;
  support.weak_lease_ns = 300000000LL;

  const auto first = support.process(
    {Point(1.00F, 0.00F, 0.15F, 1000000000LL, 1, 1000000000LL, 2000000000LL)},
    1000000000LL, 1000000000LL);
  ASSERT_EQ(first.points.size(), 1U);
  ASSERT_EQ(first.decisions.size(), 1U);
  EXPECT_EQ(first.decisions.front().state, 3U);
  EXPECT_EQ(first.points.front().source_time_ns, 1300000000LL);

  const auto duplicate = support.process(
    {Point(1.00F, 0.00F, 0.15F, 1000000000LL, 1, 1000000000LL, 2000000000LL)},
    1050000000LL, 1000000000LL);
  ASSERT_EQ(duplicate.points.size(), 1U);
  EXPECT_EQ(duplicate.decisions.front().frames, 1U);
  EXPECT_EQ(duplicate.decisions.front().state, 3U);

  const auto second = support.process(
    {Point(1.01F, 0.00F, 0.15F, 1100000000LL, 7, 1100000000LL, 2100000000LL)},
    1100000000LL, 1100000000LL);
  ASSERT_EQ(second.points.size(), 1U);
  ASSERT_EQ(second.decisions.size(), 1U);
  EXPECT_EQ(second.decisions.front().frames, 2U);
  EXPECT_EQ(second.decisions.front().state, 2U);
  // The first supporting frame still constrains the lease; support confirmation
  // must not make old geometry live longer than its earliest evidence.
  EXPECT_EQ(second.points.front().source_time_ns, 1300000000LL);

  const auto expired = support.process(
    {Point(1.01F, 0.00F, 0.15F, 1500000000LL, 8, 1500000000LL, 2500000000LL)},
    1500000000LL, 1500000000LL);
  ASSERT_EQ(expired.points.size(), 1U);
  EXPECT_EQ(expired.decisions.front().state, 3U);
}

TEST(ObstacleSupportC3, ExpiredGroundVoteCannotEraseFreshThinObstacle)
{
  auto support = Support("temporal");
  const int64_t start = 1000000000LL;
  // Ground for the first point expires before the 300 ms vote window ends.
  const auto first = support.process({Point(1.0F, 0.0F, 0.15F, start, 1,
    start, start + 150000000LL)}, start, start);
  ASSERT_TRUE(first.available);
  for (const int64_t now : {1150000000LL, 1200000000LL}) {
    const auto current = support.process({Point(1.01F, 0.0F, 0.15F, now, 2,
      now, now + 300000000LL)}, now, now);
    ASSERT_TRUE(current.available) << "expiry equality must remove a vote, not the current return";
    ASSERT_EQ(current.points.size(), 1u);
    ASSERT_EQ(current.decisions.size(), 1u);
    EXPECT_EQ(current.points.front().origin.frame_ns, now);
    EXPECT_GT(current.points.front().source_time_ns, now);
    if (now == 1150000000LL) {
      EXPECT_EQ(current.decisions.front().frames, 1u);
      EXPECT_EQ(current.decisions.front().state, 3u);
      EXPECT_EQ(current.points.front().source_time_ns, now + 300000000LL);
    } else {
      EXPECT_EQ(current.decisions.front().frames, 2u);
      EXPECT_EQ(current.decisions.front().state, 2u);
      EXPECT_EQ(current.points.front().source_time_ns, 1450000000LL);
    }
  }
}

TEST(ObstacleSupportC3, ResetGenerationCannotReuseTemporalVotes)
{
  auto support = Support("temporal");
  support.min_points = 3;
  support.min_frames = 2;

  const auto before_reset = support.process(
    {Point(1.00F, 0.00F, 0.15F, 1000000000LL, 1,
      1000000000LL, 2000000000LL, 1)},
    1000000000LL, 1000000000LL);
  ASSERT_EQ(before_reset.decisions.size(), 1U);
  EXPECT_EQ(before_reset.decisions.front().frames, 1U);
  EXPECT_EQ(before_reset.decisions.front().state, 3U);

  const auto after_reset = support.process(
    {Point(1.01F, 0.00F, 0.15F, 1100000000LL, 2,
      1100000000LL, 2100000000LL, 2)},
    1100000000LL, 1100000000LL);
  ASSERT_EQ(after_reset.decisions.size(), 1U);
  EXPECT_EQ(after_reset.decisions.front().frames, 1U);
  EXPECT_EQ(after_reset.decisions.front().state, 3U);

  const auto stale_generation = support.process(
    {Point(1.02F, 0.00F, 0.15F, 1200000000LL, 3,
      1200000000LL, 2200000000LL, 1)},
    1200000000LL, 1200000000LL);
  EXPECT_FALSE(stale_generation.available);
  EXPECT_EQ(stale_generation.diagnostic, "support_generation_regressed");
  EXPECT_TRUE(stale_generation.points.empty());
}

TEST(ObstacleSupportContract, MixedGenerationFrameFailsClosed)
{
  auto support = Support("spatial");
  const auto result = support.process({
    Point(1.00F, 0.00F, 0.15F, 1000000000LL, 1,
      1000000000LL, 2000000000LL, 1),
    Point(1.01F, 0.00F, 0.15F, 1000000000LL, 2,
      1000000000LL, 2000000000LL, 2),
  }, 1000000000LL, 1000000000LL);
  EXPECT_FALSE(result.available);
  EXPECT_EQ(result.diagnostic, "support_generation_mixed");
  EXPECT_TRUE(result.points.empty());
}

TEST(ObstacleSupportContract, MissingIdentityFailsClosed)
{
  auto support = Support("spatial");
  auto point = Point(1.0F, 0.0F, 0.15F, 1000000000LL, 1);
  point.origin.index = sentry_interfaces::no_point_identity;

  const auto result = support.process({point}, 1000000000LL, 1000000000LL);
  EXPECT_FALSE(result.available);
  EXPECT_EQ(result.diagnostic, "support_identity_missing");
  EXPECT_TRUE(result.points.empty());
}

TEST(ObstacleSupportContract, InputOverflowFailsClosed)
{
  auto support = Support("spatial");
  support.max_points = 1;
  const auto result = support.process({
    Point(1.00F, 0.00F, 0.15F, 1000000000LL, 1),
    Point(1.01F, 0.00F, 0.15F, 1000000000LL, 2)},
    1000000000LL, 1000000000LL);
  EXPECT_FALSE(result.available);
  EXPECT_EQ(result.diagnostic, "support_input_overflow");
  EXPECT_TRUE(result.points.empty());
}

TEST(ObstacleSupportContract, TrackCapacityFailureDoesNotCommitTemporalVotes)
{
  auto support = Support("temporal");
  support.min_points = 3;
  support.min_frames = 2;
  support.max_tracks = 1;

  const int64_t frame_one = 1000000000LL;
  const int64_t frame_two = 1100000000LL;
  const int64_t frame_three = 1200000000LL;
  const auto first = support.process({
    Point(1.0F, 0.0F, 0.15F, frame_one, 1)}, frame_one, frame_one);
  ASSERT_TRUE(first.available);
  ASSERT_EQ(first.decisions.size(), 1U);
  EXPECT_EQ(first.decisions.front().frames, 1U);

  const auto capacity_failure = support.process({
    Point(1.0F, 0.0F, 0.15F, frame_two, 2),
    Point(2.0F, 0.0F, 0.15F, frame_two, 3)}, frame_two, frame_two);
  EXPECT_FALSE(capacity_failure.available);
  EXPECT_EQ(capacity_failure.diagnostic, "track_capacity_exceeded");
  EXPECT_TRUE(capacity_failure.points.empty());

  const auto after_failure = support.process({
    Point(1.0F, 0.0F, 0.15F, frame_three, 4)}, frame_three, frame_three);
  ASSERT_TRUE(after_failure.available);
  ASSERT_EQ(after_failure.decisions.size(), 1U);
  EXPECT_EQ(after_failure.decisions.front().frames, 2U)
    << "the failed frame must not leave a temporal vote behind";
  EXPECT_EQ(after_failure.decisions.front().state, 2U);
}
TEST(ObstacleSupportContract, WorkBudgetFailsClosedInsteadOfTruncatingEvidence)
{
  auto support = Support("spatial");
  support.max_neighbour_work = 1;
  std::vector<terrain_analysis::OutputPoint> input;
  for (uint32_t i = 0; i < 8; ++i) {
    input.push_back(Point(1.0F + 0.01F * i, 0.0F, 0.15F, 1000000000LL, i));
  }

  const auto result = support.process(input, 1000000000LL, 1000000000LL);
  EXPECT_FALSE(result.available);
  EXPECT_EQ(result.diagnostic, "support_neighbour_budget");
}

}  // namespace
