// Copyright 2026 ITL
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include "pb_nav2_plugins/behaviors/back_up_free_space.hpp"

#include <cmath>
#include <memory>

#include "gtest/gtest.h"

namespace
{
class Probe : public pb_nav2_behaviors::BackUpFreeSpace
{
public:
  void setNode(const rclcpp_lifecycle::LifecycleNode::SharedPtr & node)
  {
    node_ = node;
    behavior_name_ = "backup";
    onConfigure();
  }

  double horizon() const { return simulate_ahead_time_; }
  using BackUpFreeSpace::findBestDirection;
};

TEST(BackUpFreeSpace, ConfiguredLookaheadIsNotSilentlyDisabled)
{
  auto node = std::make_shared<rclcpp_lifecycle::LifecycleNode>("backup_configuration_test");
  node->declare_parameter("simulate_ahead_time", 1.25);
  Probe plugin;
  plugin.setNode(node);
  EXPECT_DOUBLE_EQ(plugin.horizon(), 1.25);
}

TEST(BackUpFreeSpace, BlockedMapDoesNotInventAnEscapeDirection)
{
  auto node = std::make_shared<rclcpp_lifecycle::LifecycleNode>("backup_blocked_map_test");
  Probe plugin;
  plugin.setNode(node);
  nav2_msgs::msg::Costmap map;
  map.metadata.resolution = 0.05;
  map.metadata.size_x = 80;
  map.metadata.size_y = 80;
  map.metadata.origin.position.x = -2.0;
  map.metadata.origin.position.y = -2.0;
  map.data.assign(80 * 80, 254);
  const geometry_msgs::msg::Pose2D pose;
  const float direction = plugin.findBestDirection(map, pose, -M_PI, M_PI, 1.0, M_PI / 32.0);
  EXPECT_FALSE(std::isfinite(direction));
}

TEST(BackUpFreeSpace, WorldDirectionRespectsNonzeroLockedYaw)
{
  const auto command = pb_nav2_behaviors::velocityForWorldDirection(M_PI / 2.0, M_PI / 2.0, 0.15);
  EXPECT_NEAR(command.linear.x, 0.15, 1e-12);
  EXPECT_NEAR(command.linear.y, 0.0, 1e-12);
  geometry_msgs::msg::Pose2D pose;
  pose.theta = M_PI / 2.0;
  const auto projected = pb_nav2_behaviors::projectHolonomicMotion(pose, command, 2.0);
  EXPECT_NEAR(projected.x, 0.0, 1e-12);
  EXPECT_NEAR(projected.y, 0.30, 1e-12);
}

TEST(BackUpFreeSpace, CollisionPredictionIncludesPureLateralMotion)
{
  geometry_msgs::msg::Pose2D pose;
  geometry_msgs::msg::Twist command;
  command.linear.y = -0.15;
  const auto projected = pb_nav2_behaviors::projectHolonomicMotion(pose, command, 2.0);
  EXPECT_NEAR(projected.x, 0.0, 1e-12);
  EXPECT_NEAR(projected.y, -0.30, 1e-12);
}

TEST(BackUpFreeSpace, WestCorridorCrossingAngleBoundaryRemainsUsable)
{
  auto node = std::make_shared<rclcpp_lifecycle::LifecycleNode>("backup_west_corridor_test");
  Probe plugin;
  plugin.setNode(node);
  nav2_msgs::msg::Costmap map;
  map.metadata.resolution = 0.05;
  map.metadata.size_x = 80;
  map.metadata.size_y = 80;
  map.metadata.origin.position.x = -2.0;
  map.metadata.origin.position.y = -2.0;
  for (int y = 0; y < 80; ++y) {
    for (int x = 0; x < 80; ++x) {
      const double wx = -2.0 + (x + 0.5) * 0.05;
      const double wy = -2.0 + (y + 0.5) * 0.05;
      map.data.push_back(wx < 0.3 && std::abs(wy) < 0.2 ? 0 : 254);
    }
  }
  const geometry_msgs::msg::Pose2D pose;
  const auto direction = plugin.findBestDirection(map, pose, -M_PI, M_PI, 1.0, M_PI / 32.0);
  ASSERT_TRUE(std::isfinite(direction));
  EXPECT_LT(std::cos(direction), -0.98);
  EXPECT_LT(std::abs(std::sin(direction)), 0.1);
}
}  // namespace

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  rclcpp::init(argc, argv);
  const int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
