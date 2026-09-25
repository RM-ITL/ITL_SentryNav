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

// 计划 task-2026-09-14-near-cloud-software.md §3 A1 / §7 节点级反例：
// - 成员严格过期：单高点离开后输出不含超过 decayTime 的来源（1.1 s 残留反例）。
// - 地面先过期、障碍持续出现：必须报告地面不可用；严格模式暂停正式输出，
//   恢复需要新的有效观测。
// - 有效地面 + 真实空地：正常输出，不误判故障。
// - 重复戳不重复计数；时间回退清缓存并升代次。
// - 输出点携带 t_sec/t_nsec 到期时刻，消费端可用当前水位比较。
//
// 时间控制：全部用消息戳驱动（节点过期逻辑只用注册帧戳），不依赖系统时钟。

#include <gtest/gtest.h>

#include <chrono>
#include <cstdlib>
#include <csignal>
#include <memory>
#include <string>
#include <sys/wait.h>
#include <thread>
#include <vector>

#include "ament_index_cpp/get_package_prefix.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "sentry_interfaces/msg/terrain_cloud_status.hpp"
#include "terrain_analysis/terrain_validity.hpp"

namespace
{

using namespace std::chrono_literals;

struct ObservedFrame
{
  bool has_cloud = false;
  bool has_status = false;
  sentry_interfaces::msg::TerrainCloudStatus status;
  std::vector<terrain_analysis::OutputPoint> points;
};

class TerrainNodeHarness
{
public:
  explicit TerrainNodeHarness(const std::string & extra_args)
  : extra_args_(extra_args)
  {
    rclcpp::init(0, nullptr);
    node_ = rclcpp::Node::make_shared("terrain_node_test");
    cloud_pub_ = node_->create_publisher<sensor_msgs::msg::PointCloud2>(
      "/uut/registered_scan", 5);
    status_sub_ = node_->create_subscription<sentry_interfaces::msg::TerrainCloudStatus>(
      "/uut/terrain_map_status", 10,
      [this](sentry_interfaces::msg::TerrainCloudStatus::ConstSharedPtr msg) {
        last_status_ = *msg;
      });
    cloud_sub_ = node_->create_subscription<sensor_msgs::msg::PointCloud2>(
      "/uut/terrain_map", 10,
      [this](sensor_msgs::msg::PointCloud2::ConstSharedPtr msg) {
        last_cloud_ = *msg;
      });
  }

  ~TerrainNodeHarness()
  {
    if (child_pid_ > 0) {
      kill(child_pid_, SIGINT);
      int status = 0;
      waitpid(child_pid_, &status, 0);
    }
    rclcpp::shutdown();
  }

  // 启动 UUT 并等待就绪；失败返回 false（日志在 /tmp/terrain_uut_<pid>.log）。
  bool start()
  {
    const std::string prefix = ament_index_cpp::get_package_prefix("terrain_analysis");
    const std::string command = prefix + "/lib/terrain_analysis/terrainAnalysis --ros-args " +
      "-r __ns:=/uut " + extra_args_ + " > /tmp/terrain_uut_" +
      std::to_string(getpid()) + ".log 2>&1 & echo $!";
    FILE * pipe = popen(command.c_str(), "r");
    if (pipe == nullptr) {
      return false;
    }
    char buffer[64] = {0};
    const char * read_result = fgets(buffer, sizeof(buffer), pipe);
    pclose(pipe);
    if (read_result == nullptr) {
      return false;
    }
    child_pid_ = static_cast<pid_t>(atoi(buffer));
    if (child_pid_ <= 0) {
      return false;
    }

    // 等待 UUT 订阅与发布就绪：发送探针帧直到收到状态。
    const auto deadline = std::chrono::steady_clock::now() + 10s;
    while (std::chrono::steady_clock::now() < deadline) {
      publishFrame(9990, {}, {});
      if (last_status_.header.stamp.sec != 0 || last_status_.header.stamp.nanosec != 0U) {
        return true;
      }
      std::this_thread::sleep_for(50ms);
    }
    return false;
  }

  // 发布一帧并等待对应戳的状态（可选等待数据云）。
  ObservedFrame publishFrame(
    int64_t stamp_deci, const std::vector<std::vector<double>> & ground_xyz,
    const std::vector<std::vector<double>> & elevated_xyz, bool expect_cloud = true,
    double timeout_s = 3.0)
  {
    std::vector<terrain_analysis::OutputPoint> raw;
    for (const auto & xyz : ground_xyz) {
      terrain_analysis::OutputPoint point;
      point.x = static_cast<float>(xyz[0]);
      point.y = static_cast<float>(xyz[1]);
      point.z = static_cast<float>(xyz[2]);
      point.source_time_ns = stamp_deci * 100000000LL;
      raw.push_back(point);
    }
    for (const auto & xyz : elevated_xyz) {
      terrain_analysis::OutputPoint point;
      point.x = static_cast<float>(xyz[0]);
      point.y = static_cast<float>(xyz[1]);
      point.z = static_cast<float>(xyz[2]);
      point.source_time_ns = stamp_deci * 100000000LL;
      raw.push_back(point);
    }
    // 注册输入没有 t 字段：直接用 xyz 构造最小 PointCloud2。
    sensor_msgs::msg::PointCloud2 cloud;
    cloud.fields.resize(4);
    const char * names[4] = {"x", "y", "z", "intensity"};
    for (size_t i = 0; i < 4; ++i) {
      cloud.fields[i].name = names[i];
      cloud.fields[i].datatype = sensor_msgs::msg::PointField::FLOAT32;
      cloud.fields[i].offset = static_cast<uint32_t>(i * 4);
      cloud.fields[i].count = 1;
    }
    cloud.header.stamp = terrain_analysis::nsToStamp(stamp_deci * 100000000LL);
    cloud.header.frame_id = "odom";
    cloud.height = 1;
    cloud.width = static_cast<uint32_t>(raw.size());
    cloud.is_dense = true;
    cloud.is_bigendian = false;
    cloud.point_step = 16;
    cloud.row_step = cloud.point_step * cloud.width;
    cloud.data.resize(cloud.row_step);
    for (size_t i = 0; i < raw.size(); ++i) {
      float values[4] = {raw[i].x, raw[i].y, raw[i].z, 0.0f};
      memcpy(cloud.data.data() + i * cloud.point_step, values, sizeof(values));
    }

    last_status_ = sentry_interfaces::msg::TerrainCloudStatus();
    last_cloud_ = sensor_msgs::msg::PointCloud2();
    cloud_pub_->publish(cloud);

    ObservedFrame observed;
    const auto deadline =
      std::chrono::steady_clock::now() +
      std::chrono::duration_cast<std::chrono::steady_clock::duration>(
      std::chrono::duration<double>(timeout_s));
    while (std::chrono::steady_clock::now() < deadline) {
      rclcpp::spin_some(node_);
      const bool status_ready = last_status_.header.stamp.sec != 0 ||
        last_status_.header.stamp.nanosec != 0U;
      const bool cloud_ready = !expect_cloud ||
        (last_cloud_.header.stamp.sec != 0 || last_cloud_.header.stamp.nanosec != 0U);
      if (status_ready && cloud_ready) {
        observed.has_status = true;
        observed.status = last_status_;
        if (!last_cloud_.data.empty() || last_cloud_.width > 0) {
          observed.has_cloud = terrain_analysis::parseTimedCloud(last_cloud_, observed.points);
          if (!observed.has_cloud) {
            observed.points.clear();
          }
        }
        return observed;
      }
      std::this_thread::sleep_for(2ms);
    }
    // 超时：只填状态（可能本就期望暂停发布）。
    observed.has_status = last_status_.header.stamp.sec != 0 ||
      last_status_.header.stamp.nanosec != 0U;
    observed.status = last_status_;
    if (!last_cloud_.data.empty()) {
      observed.has_cloud = terrain_analysis::parseTimedCloud(last_cloud_, observed.points);
    }
    return observed;
  }

  // 只发帧不等回包（快进场景）。
  static bool hasPointNear(
    const std::vector<terrain_analysis::OutputPoint> & points, double x, double y,
    double intensity_min, double intensity_max)
  {
    for (const auto & point : points) {
      if (std::abs(point.x - x) < 0.05 && std::abs(point.y - y) < 0.05 &&
        point.intensity >= intensity_min && point.intensity <= intensity_max) {
        return true;
      }
    }
    return false;
  }

  static std::vector<std::vector<double>> groundCluster()
  {
    // Independent 5 cm geometry cells, so repeated frames cannot inflate support.
    std::vector<std::vector<double>> ground;
    for (int x = 0; x < 4; ++x) {
      for (int y = 0; y < 4; ++y) {
        ground.push_back({1.91 + x * 0.06, -0.09 + y * 0.06, 0.0});
      }
    }
    return ground;
  }

private:
  rclcpp::Node::SharedPtr node_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_pub_;
  rclcpp::Subscription<sentry_interfaces::msg::TerrainCloudStatus>::SharedPtr status_sub_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_sub_;
  sentry_interfaces::msg::TerrainCloudStatus last_status_;
  sensor_msgs::msg::PointCloud2 last_cloud_;
  pid_t child_pid_ = -1;
  std::string extra_args_;
};

const char * kStrictArgs =
  "-p decayTime:=0.5 -p noDecayDis:=0.0 -p minBlockPointNum:=10 -p useSorting:=false "
  "-p clearDyObs:=false -p scanVoxelSize:=0.05 -p minRelZ:=-1.5 -p maxRelZ:=0.2 "
  "-p disRatioZ:=0.2 -p vehicleHeight:=0.65 -p ground_required_radius:=5.0 "
  "-p voxelPointUpdateThre:=100 -p voxelTimeUpdateThre:=1.0 -p strict_validity:=true";

TEST(TerrainNodeStrictValidity, DenseObstacleCannotReplaceExpiredGround)
{
  TerrainNodeHarness harness(kStrictArgs);
  ASSERT_TRUE(harness.start());
  const auto ground = TerrainNodeHarness::groundCluster();
  auto obstacle = ground;
  for (auto & point : obstacle) {point[2] = 0.15;}
  const auto initial = harness.publishFrame(6000, ground, obstacle);
  ASSERT_TRUE(initial.has_status);
  ASSERT_TRUE(initial.status.ground_valid);
  for (int64_t t = 6001; t <= 6004; ++t) {
    harness.publishFrame(t, {}, obstacle);
  }
  const auto lost = harness.publishFrame(6005, {}, obstacle, false, 0.4);
  ASSERT_TRUE(lost.has_status);
  EXPECT_FALSE(lost.status.ground_valid);
  EXPECT_FALSE(lost.status.output_valid);
  EXPECT_FALSE(lost.has_cloud);
  const auto recovered = harness.publishFrame(6006, ground, obstacle);
  ASSERT_TRUE(recovered.has_status);
  EXPECT_TRUE(recovered.status.ground_valid);
}

TEST(TerrainNodeStrictValidity, SurvivingMemberIsRecomputedAfterAggregateExpires)
{
  TerrainNodeHarness harness(std::string(kStrictArgs) + " -p voxelPointUpdateThre:=1");
  ASSERT_TRUE(harness.start());
  const auto ground = TerrainNodeHarness::groundCluster();
  harness.publishFrame(6100, ground, {{2.011, 0.01, 0.16}});
  harness.publishFrame(6101, ground, {{2.041, 0.01, 0.16}});
  for (int64_t t = 6102; t <= 6104; ++t) {
    harness.publishFrame(t, ground, {});
  }
  const auto surviving = harness.publishFrame(6105, ground, {});
  ASSERT_TRUE(surviving.has_cloud);
  bool found = false;
  for (const auto & point : surviving.points) {
    if (point.intensity > 0.1f) {
      EXPECT_NEAR(point.x, 2.041f, 1e-5f);
      found = true;
    }
  }
  EXPECT_TRUE(found) << "Only the expired member may disappear, not its fresh neighbour";
}

// A3.1 复用 1.1 s 残留反例：单高点停止输入后，decayTime=0.5 内必须消失；
// 旧实现最后保留 1.1 s（见 outputs/near_cloud_root_cause_20260913/baseline_lifetime.json）。
TEST(TerrainNodeStrictValidity, ElevatedPointExpiresAtDecayTime)
{
  TerrainNodeHarness harness(kStrictArgs);
  ASSERT_TRUE(harness.start()) << "UUT 启动失败";
  const auto ground = TerrainNodeHarness::groundCluster();
  const std::vector<std::vector<double>> elevated = {{2.05, 0.05, 0.15}};

  // 建立地面 + 高点，10 Hz 输入（整数 0.1 s 步进，避免浮点漂移）。
  for (int64_t t = 1000; t <= 1003; ++t) {
    const auto observed = harness.publishFrame(t, ground, elevated);
    ASSERT_TRUE(observed.has_status) << "t=" << t;
    EXPECT_TRUE(observed.status.ground_valid) << "t=" << t;
  }
  // 停止高点，只保留地面；1007 时高点年龄 0.4 s，仍应在输出中。
  ObservedFrame at_boundary;
  for (int64_t t = 1004; t <= 1007; ++t) {
    at_boundary = harness.publishFrame(t, ground, {});
    ASSERT_TRUE(at_boundary.has_status) << "t=" << t;
    EXPECT_TRUE(at_boundary.status.ground_valid) << "t=" << t;
  }
  EXPECT_TRUE(TerrainNodeHarness::hasPointNear(at_boundary.points, 2.05, 0.05, 0.10, 0.20))
    << "年龄 0.4 s 时高点仍在";
  // 高点最后来源 100.3：1008 时年龄 0.5 s 达到寿命（整数截止边界，必须消失）。
  const auto after_expiry = harness.publishFrame(1008, ground, {});
  ASSERT_TRUE(after_expiry.has_status);
  EXPECT_FALSE(TerrainNodeHarness::hasPointNear(after_expiry.points, 2.05, 0.05, 0.10, 0.20))
    << "达到 decayTime 的成员必须消失（旧实现保留 1.1 s）";
  const auto later = harness.publishFrame(1009, ground, {});
  ASSERT_TRUE(later.has_status);
  EXPECT_FALSE(TerrainNodeHarness::hasPointNear(later.points, 2.05, 0.05, 0.10, 0.20));
  ASSERT_TRUE(after_expiry.has_status);
  EXPECT_FALSE(TerrainNodeHarness::hasPointNear(after_expiry.points, 2.05, 0.05, 0.10, 0.20))
    << "过期成员仍出现在输出中";
  EXPECT_TRUE(after_expiry.status.ground_valid);
  // 地面点（离地高度≈0）仍在：有效空地不被误判。
  EXPECT_TRUE(TerrainNodeHarness::hasPointNear(later.points, 2.0, 0.0, -0.05, 0.05));
  // 有效期编码：输出点的到期时刻必须晚于当前水位（可消费），且贴近 watermark+0.1。
  int64_t latest_expiry = 0;
  for (const auto & point : later.points) {
    if (point.source_time_ns > latest_expiry) {
      latest_expiry = point.source_time_ns;
    }
  }
  const int64_t watermark_ns = 1009LL * 100000000LL;
  ASSERT_GT(latest_expiry, watermark_ns) << "输出点到期时刻必须晚于发布水位";
  // 到期时刻受当前证据（成员与地面样本）最早到期约束；任何点不得晚于
  // 自身成员寿命 decayTime。折叠聚合携带最早成员时间，窗口可能更短（保守方向）。
  EXPECT_LE(latest_expiry - watermark_ns, static_cast<int64_t>(0.5e9))
    << "输出点到期时刻不得晚于成员寿命 decayTime";
}

// A3.2 地面先过期、障碍持续出现：必须报告地面不可用；严格模式不发新鲜空云。
TEST(TerrainNodeStrictValidity, GroundExpiryWithPersistentObstaclePausesOutput)
{
  TerrainNodeHarness harness(kStrictArgs);
  ASSERT_TRUE(harness.start()) << "UUT 启动失败";
  const auto ground = TerrainNodeHarness::groundCluster();
  const std::vector<std::vector<double>> elevated = {{2.05, 0.05, 0.15}};

  // 阶段 1：建立有效地面与真障碍。
  for (int64_t t = 2000; t <= 2003; ++t) {
    const auto observed = harness.publishFrame(t, ground, elevated);
    ASSERT_TRUE(observed.has_status);
    ASSERT_TRUE(observed.status.ground_valid) << "t=" << t;
    ASSERT_TRUE(TerrainNodeHarness::hasPointNear(observed.points, 2.05, 0.05, 0.10, 0.20))
      << "真障碍在地面有效时保留";
  }
  // 阶段 2：地面停止输入（其最后来源 200.3 于 200.8 达到寿命），障碍持续。
  for (int64_t t = 2004; t <= 2007; ++t) {
    const auto observed = harness.publishFrame(t, {}, elevated);
    ASSERT_TRUE(observed.has_status) << "t=" << t;
  }
  {
    const auto observed = harness.publishFrame(2007, {}, elevated);
    ASSERT_TRUE(observed.has_status);
    EXPECT_TRUE(observed.status.ground_valid) << "地面年龄 0.4 s 仍有效";
  }
  // 2008：地面来源达到寿命（整数截止边界），障碍点仍在输入。必须报告不可用且暂停输出。
  const auto ground_lost = harness.publishFrame(2008, {}, elevated, false, 1.0);
  ASSERT_TRUE(ground_lost.has_status) << "状态必须持续发布（与数据同帧配对）";
  EXPECT_FALSE(ground_lost.status.ground_valid);
  EXPECT_FALSE(ground_lost.status.output_valid);
  EXPECT_GT(ground_lost.status.unexplained_points, 0u);
  EXPECT_EQ(ground_lost.status.diagnostic, "ground_support_missing");
  EXPECT_FALSE(ground_lost.has_cloud) << "严格模式不得以新鲜空云推进 costmap";

  // 不能用新鲜空 terrain 解锁：继续只有障碍的帧保持不可用。
  const auto still_lost = harness.publishFrame(2015, {}, elevated, false, 1.0);
  ASSERT_TRUE(still_lost.has_status);
  EXPECT_FALSE(still_lost.status.ground_valid);

  // 恢复：新的有效地面观测（不是旧缓存或时间流逝）建立。
  for (int64_t t = 2020; t <= 2022; ++t) {
    const auto observed = harness.publishFrame(t, ground, elevated);
    ASSERT_TRUE(observed.has_status) << "t=" << t;
    EXPECT_TRUE(observed.status.ground_valid) << "新地面观测后恢复";
    EXPECT_TRUE(observed.status.output_valid);
  }
  const auto recovered = harness.publishFrame(2023, ground, elevated);
  ASSERT_TRUE(recovered.has_status);
  EXPECT_TRUE(recovered.status.ground_valid);
  EXPECT_TRUE(TerrainNodeHarness::hasPointNear(recovered.points, 2.05, 0.05, 0.10, 0.20))
    << "恢复后真障碍保留";
}

// 有效地面 + 真实空地：空障碍输出保持可用（不把点数为零一概判故障）。
TEST(TerrainNodeStrictValidity, ValidGroundEmptyObstacleStaysAvailable)
{
  TerrainNodeHarness harness(kStrictArgs);
  ASSERT_TRUE(harness.start()) << "UUT 启动失败";
  const auto ground = TerrainNodeHarness::groundCluster();

  for (int64_t t = 3000; t <= 3003; ++t) {
    const auto observed = harness.publishFrame(t, ground, {});
    ASSERT_TRUE(observed.has_status) << "t=" << t;
    EXPECT_TRUE(observed.status.ground_valid);
    EXPECT_TRUE(observed.status.output_valid);
    EXPECT_EQ(observed.status.unexplained_points, 0u);
    EXPECT_TRUE(TerrainNodeHarness::hasPointNear(observed.points, 2.0, 0.0, -0.05, 0.05))
      << "地面点（离地≈0）正常输出";
  }
}

// A1.4：重复戳不重复计数；携带额外点的重复帧不被堆叠。
TEST(TerrainNodeStrictValidity, DuplicateFrameDoesNotDoubleCount)
{
  TerrainNodeHarness harness(kStrictArgs);
  ASSERT_TRUE(harness.start()) << "UUT 启动失败";
  const auto ground = TerrainNodeHarness::groundCluster();

  for (int64_t t = 4000; t <= 4002; ++t) {
    harness.publishFrame(t, ground, {});
  }
  // 重复帧带一个额外高点：同戳不堆叠，额外点不得出现。
  const std::vector<std::vector<double>> extra = {{2.5, 0.0, 0.15}};
  const auto duplicate = harness.publishFrame(4002, ground, extra);
  ASSERT_TRUE(duplicate.has_status);
  EXPECT_EQ(duplicate.status.diagnostic, "duplicate_frame");
  EXPECT_EQ(duplicate.status.input_points, 0u) << "重复帧不重新计数";
  EXPECT_FALSE(TerrainNodeHarness::hasPointNear(duplicate.points, 2.5, 0.0, 0.10, 0.20))
    << "重复帧携带的额外点不得进入缓存";

  // 新戳（无额外点）后额外点仍不存在。
  const auto next = harness.publishFrame(4003, ground, {});
  ASSERT_TRUE(next.has_status);
  EXPECT_NE(next.status.diagnostic, "duplicate_frame");
  EXPECT_FALSE(TerrainNodeHarness::hasPointNear(next.points, 2.5, 0.0, 0.10, 0.20));
}

// A1.4：时间回退清除旧缓存并升代次。
TEST(TerrainNodeStrictValidity, ClockRewindClearsCacheAndBumpsGeneration)
{
  TerrainNodeHarness harness(kStrictArgs);
  ASSERT_TRUE(harness.start()) << "UUT 启动失败";
  const auto ground = TerrainNodeHarness::groundCluster();
  const std::vector<std::vector<double>> elevated = {{2.05, 0.05, 0.15}};

  for (int64_t t = 5000; t <= 5002; ++t) {
    const auto observed = harness.publishFrame(t, ground, elevated);
    ASSERT_TRUE(observed.has_status);
    ASSERT_TRUE(observed.status.ground_valid);
  }
  const auto before = harness.publishFrame(5003, ground, elevated);
  ASSERT_TRUE(before.has_status);
  const uint32_t generation_before = before.status.reset_generation;

  // 回退到更早时间且只带障碍点：旧地面缓存必须被清除（否则支持数仍够）。
  const auto rewound = harness.publishFrame(4999, {}, elevated, false, 1.0);
  ASSERT_TRUE(rewound.has_status);
  EXPECT_EQ(rewound.status.reset_generation, generation_before + 1)
    << "时间回退必须升代次";
  EXPECT_EQ(rewound.status.diagnostic, "clock_rewind_recovery");
  EXPECT_FALSE(rewound.status.ground_valid)
    << "回退清除后旧地面缓存不得继续提供支持";

  // 新帧恢复。
  const auto recovered = harness.publishFrame(5000, ground, elevated);
  ASSERT_TRUE(recovered.has_status);
  EXPECT_TRUE(recovered.status.ground_valid) << "回退后新观测恢复";
}

}  // namespace

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
