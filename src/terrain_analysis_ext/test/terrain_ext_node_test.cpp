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

// 计划 task-2026-09-14-near-cloud-software.md §3 A1.5 节点级反例：
// - ext 合并近场必须按当前发布水位复核每个成员的到期时刻：
//   来源 9.6 s（local 寿命 0.5 s，到期 10.1 s），local 10.0 s 发布，
//   ext 10.2 s 复用时帧龄仅 0.2 s < 0.3 s 新鲜度门，但来源已 0.6 s——必须阻止。
// - 借用聚合全部到期且 ext 无法从成员重算：本帧不可用，不能把缺失近场发成空闲。
// - local 状态未与数据配对：明确拒绝，不静默退回只看帧戳。
// - 旧版 local 输出缺少 t_sec/t_nsec：明确拒绝合并。

#include <gtest/gtest.h>

#include <chrono>
#include <csignal>
#include <cstdlib>
#include <memory>
#include <string>
#include <sys/wait.h>
#include <thread>
#include <vector>

#include "ament_index_cpp/get_package_prefix.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rosgraph_msgs/msg/clock.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "sentry_interfaces/msg/terrain_cloud_status.hpp"
#include "sentry_interfaces/msg/obstacle_cloud_status.hpp"
#include "terrain_analysis/terrain_validity.hpp"

namespace
{

using namespace std::chrono_literals;

class TerrainExtHarness
{
public:
  TerrainExtHarness()
  {
    rclcpp::init(0, nullptr);
    node_ = rclcpp::Node::make_shared("terrain_ext_node_test");
    clock_pub_ = node_->create_publisher<rosgraph_msgs::msg::Clock>("/clock", 10);
    scan_pub_ = node_->create_publisher<sensor_msgs::msg::PointCloud2>("/uut2/registered_scan", 5);
    fine_pub_ = node_->create_publisher<sensor_msgs::msg::PointCloud2>(
      "/uut2/registered_scan_obstacles", rclcpp::SensorDataQoS());
    fine_status_pub_ = node_->create_publisher<sentry_interfaces::msg::ObstacleCloudStatus>(
      "/uut2/obstacle_cloud_status", 10);
    local_pub_ = node_->create_publisher<sensor_msgs::msg::PointCloud2>("/uut2/terrain_map", 2);
    local_status_pub_ = node_->create_publisher<sentry_interfaces::msg::TerrainCloudStatus>(
      "/uut2/terrain_map_status", 5);
    status_sub_ = node_->create_subscription<sentry_interfaces::msg::TerrainCloudStatus>(
      "/uut2/terrain_map_ext_status", 10,
      [this](sentry_interfaces::msg::TerrainCloudStatus::ConstSharedPtr msg) {
        last_status_ = *msg;
      });
    cloud_sub_ = node_->create_subscription<sensor_msgs::msg::PointCloud2>(
      "/uut2/terrain_map_ext", 10,
      [this](sensor_msgs::msg::PointCloud2::ConstSharedPtr msg) {
        last_cloud_ = *msg;
      });
  }

  ~TerrainExtHarness()
  {
    if (child_pid_ > 0) {
      kill(child_pid_, SIGTERM);
      int status = 0;
      waitpid(child_pid_, &status, 0);
      child_pid_ = -1;
    }
    cloud_sub_.reset();
    status_sub_.reset();
    scan_pub_.reset();
    fine_pub_.reset();
    fine_status_pub_.reset();
    local_pub_.reset();
    local_status_pub_.reset();
    clock_pub_.reset();
    node_.reset();
    if (rclcpp::ok()) {
      rclcpp::shutdown();
    }
  }

  bool strict_{true};
  bool filtered_{false};
  bool fine_ground_{true};
  bool mask_unknown_{false}, local_partial_{false}, far_unknown_{false}, fine_near_only_{false};

  bool start()
  {
    const std::string prefix = ament_index_cpp::get_package_prefix("terrain_analysis_ext");
    const std::string command = prefix + "/lib/terrain_analysis_ext/terrainAnalysisExt " +
      "--ros-args -r __ns:=/uut2 -p use_sim_time:=true "
      "-p decayTime:=0.2 -p noDecayDis:=0.0 -p useSorting:=false "
      "-p checkTerrainConn:=false -p localTerrainMapRadius:=4.0 "
      "-p localTerrainMapTimeout:=0.3 -p ground_required_radius:=6.0 "
      "-p ground_support_min:=1 -p strict_validity:=" + (strict_ ? "true" : "false") +
      (filtered_ ? " -p obstacle_cloud_mode:=filtered -p obstacle_support_mode:=representative" : "") +
      (mask_unknown_ ? " -p mask_unknown_ground:=true" : "") +
      " > /tmp/terrain_ext_uut_" + std::to_string(getpid()) + ".log 2>&1 & echo $!";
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
    // 就绪探测：低时间戳（低于正式测试戳，避免回退），新鲜 local 成员；
    // 直到收到诊断 ok 的状态，证明数据/状态/发布整链就绪。
    const auto deadline = std::chrono::steady_clock::now() + 10s;
    int64_t probe_deci = 13;
    while (std::chrono::steady_clock::now() < deadline) {
      // 递增探针戳：重复戳会被 UUT 记为 duplicate_frame，无法证明整链就绪。
      drive(probe_deci, probe_deci + 5, probe_deci + 2, true);
      if (last_status_.diagnostic == "ok") {
        return true;
      }
      ++probe_deci;
      std::this_thread::sleep_for(50ms);
    }
    return false;
  }

  // 发布一对 local（数据+状态）后驱动 ext 处理一帧注册输入。
  // local_deci：local 帧戳；member_expiry_deci：近场成员到期时刻；
  // ext_deci：ext 水位；paired：状态是否与数据同帧配对。
  void drive(int64_t local_deci, int64_t member_expiry_deci, int64_t ext_deci, bool paired,
    bool with_time_fields = true, bool ground_valid = true, bool empty_local = false,
    std::vector<int64_t> local_expiry_deci = {})
  {
    rosgraph_msgs::msg::Clock clock;
    clock.clock = terrain_analysis::nsToStamp(ext_deci * 100000000LL);
    clock_pub_->publish(clock);
    std::this_thread::sleep_for(20ms);
    // local 近场点（距车 1 m，intensity 为离地高度）。
    terrain_analysis::OutputPoint near_point;
    near_point.x = 1.0f;
    near_point.y = 0.0f;
    near_point.z = 0.1f;
    near_point.intensity = 0.1f;
    const auto expiries = local_expiry_deci.empty() ?
      std::vector<int64_t>{member_expiry_deci} : std::move(local_expiry_deci);
    std::vector<terrain_analysis::OutputPoint> local_points;
    if (!empty_local) {
      local_points.reserve(expiries.size());
      for (size_t i = 0; i < expiries.size(); ++i) {
        auto point = near_point;
        point.x += static_cast<float>(i) * 0.2F;
        point.source_time_ns = expiries[i] * 100000000LL;
        local_points.push_back(point);
      }
    }
    sensor_msgs::msg::PointCloud2 local_cloud;
    if (with_time_fields) {
      terrain_analysis::buildOutputCloud(
        local_points, "odom", terrain_analysis::nsToStamp(local_deci * 100000000LL), local_cloud);
    } else {
      // 旧版格式：只有 x/y/z/intensity。
      local_cloud.fields.resize(4);
      const char * names[4] = {"x", "y", "z", "intensity"};
      for (size_t i = 0; i < 4; ++i) {
        local_cloud.fields[i].name = names[i];
        local_cloud.fields[i].datatype = sensor_msgs::msg::PointField::FLOAT32;
        local_cloud.fields[i].offset = static_cast<uint32_t>(i * 4);
        local_cloud.fields[i].count = 1;
      }
      local_cloud.header.stamp = terrain_analysis::nsToStamp(local_deci * 100000000LL);
      local_cloud.header.frame_id = "odom";
      local_cloud.height = 1;
      local_cloud.width = 1;
      local_cloud.is_dense = true;
      local_cloud.is_bigendian = false;
      local_cloud.point_step = 16;
      local_cloud.row_step = 16;
      local_cloud.data.resize(16);
      float values[4] = {near_point.x, near_point.y, near_point.z, near_point.intensity};
      memcpy(local_cloud.data.data(), values, sizeof(values));
    }
    local_pub_->publish(local_cloud);
    rclcpp::spin_some(node_);
    std::this_thread::sleep_for(10ms);

    sentry_interfaces::msg::TerrainCloudStatus status;
    status.header.frame_id = "odom";
    status.header.stamp = terrain_analysis::nsToStamp(
      (paired ? local_deci : local_deci - 7) * 100000000LL);
    status.source = "terrain_analysis";
    status.ground_valid = ground_valid;
    status.output_valid = ground_valid;
    if (local_partial_) {
      status.ground_valid = false;
      status.partial_output = status.output_valid = true;
      status.unknown_bounds = {1.4F, -.1F, 1.6F, .1F};
    }
    status.input_points = static_cast<uint32_t>(local_points.size());
    status.output_points = static_cast<uint32_t>(local_points.size());
    status.watermark = terrain_analysis::nsToStamp(local_deci * 100000000LL);
    status.valid_until = terrain_analysis::nsToStamp(member_expiry_deci * 100000000LL);
    const int64_t oldest_expiry_deci = local_points.empty() ? member_expiry_deci :
      std::min_element(local_points.begin(), local_points.end(),
        [](const auto & lhs, const auto & rhs) {
          return lhs.source_time_ns < rhs.source_time_ns;
        })->source_time_ns / 100000000LL;
    status.oldest_source = terrain_analysis::nsToStamp(
      (empty_local ? local_deci : oldest_expiry_deci - 5) * 100000000LL);
    status.diagnostic = "ok";
    local_status_pub_->publish(status);
    rclcpp::spin_some(node_);
    // 至少让 UUT 的 100 Hz 主循环完成一轮，先处理 local 数据与状态，
    // 再送注册帧（订阅回调顺序不保证，不能依赖同轮内先后）。
    std::this_thread::sleep_for(50ms);

    // 注册输入：空远场（只驱动处理）。
    sensor_msgs::msg::PointCloud2 scan;
    scan.fields.resize(4);
    const char * names[4] = {"x", "y", "z", "intensity"};
    for (size_t i = 0; i < 4; ++i) {
      scan.fields[i].name = names[i];
      scan.fields[i].datatype = sensor_msgs::msg::PointField::FLOAT32;
      scan.fields[i].offset = static_cast<uint32_t>(i * 4);
      scan.fields[i].count = 1;
    }
    scan.header.stamp = terrain_analysis::nsToStamp(ext_deci * 100000000LL);
    scan.header.frame_id = "odom";
    scan.height = 1;
    scan.width = 0;
    scan.is_dense = true;
    scan.is_bigendian = false;
    scan.point_step = 16;
    scan.row_step = 0;
    if (filtered_) {
      const int64_t stamp = ext_deci * 100000000LL;
      sentry_interfaces::PointSource origin;
      origin.frame_ns = stamp - 100000000LL;
      origin.interval_ns = origin.frame_ns;
      origin.measurement_ns = stamp - 20000000LL;
      origin.generation = 1;
      origin.index = 0;
      std::vector<sentry_interfaces::ProvenancePoint> points;
      if (fine_ground_) {
        points.push_back({5.0F, 0.0F, 0.0F, 0.0F, origin, stamp + 50000000LL});
      }
      origin.index = 1;
      points.push_back({5.0F, 0.0F, 0.18F, 0.0F, origin, stamp + 300000000LL});
      if (far_unknown_) {
        origin.index = 2;
        points.push_back({5.0F, 1.6F, 0.18F, 0.0F, origin, stamp + 300000000LL});
      }
      if (fine_near_only_) {
        for (auto & point : points) {point.x = 1.0F;}
      }
      std_msgs::msg::Header header;
      header.frame_id = "odom";
      header.stamp = terrain_analysis::nsToStamp(origin.measurement_ns);
      const auto fine = sentry_interfaces::provenanceCloud(points, header);
      sentry_interfaces::msg::ObstacleCloudStatus fine_status;
      fine_status.header = header;
      fine_status.header.frame_id = "camera_init";
      fine_status.interval_start = terrain_analysis::nsToStamp(origin.frame_ns);
      fine_status.interval_end = scan.header.stamp;
      fine_status.oldest_measurement = header.stamp;
      fine_status.healthy = true;
      fine_status.complete = true;
      fine_status.reset_generation = 1;
      fine_status.input_points = points.size();
      fine_status.output_points = points.size();
      fine_status.diagnostic = "ok";
      for (int i = 0; i < 10; ++i) {
        fine_pub_->publish(fine);
        fine_status_pub_->publish(fine_status);
        rclcpp::spin_some(node_);
        std::this_thread::sleep_for(5ms);
      }
    }
    scan_pub_->publish(scan);

    last_status_ = sentry_interfaces::msg::TerrainCloudStatus();
    last_cloud_ = sensor_msgs::msg::PointCloud2();
    const auto deadline = std::chrono::steady_clock::now() + 3s;
    while (std::chrono::steady_clock::now() < deadline) {
      rclcpp::spin_some(node_);
      if (last_status_.header.stamp.sec != 0 || last_status_.header.stamp.nanosec != 0U) {
        return;
      }
      std::this_thread::sleep_for(2ms);
    }
  }

  bool receivedCloud() const
  {
    return last_cloud_.header.stamp.sec != 0 || last_cloud_.header.stamp.nanosec != 0U;
  }

  const sentry_interfaces::msg::TerrainCloudStatus & status() const { return last_status_; }
  const sensor_msgs::msg::PointCloud2 & cloud() const { return last_cloud_; }

private:
  rclcpp::Node::SharedPtr node_;
  rclcpp::Publisher<rosgraph_msgs::msg::Clock>::SharedPtr clock_pub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr scan_pub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr fine_pub_;
  rclcpp::Publisher<sentry_interfaces::msg::ObstacleCloudStatus>::SharedPtr fine_status_pub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr local_pub_;
  rclcpp::Publisher<sentry_interfaces::msg::TerrainCloudStatus>::SharedPtr local_status_pub_;
  rclcpp::Subscription<sentry_interfaces::msg::TerrainCloudStatus>::SharedPtr status_sub_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_sub_;
  sentry_interfaces::msg::TerrainCloudStatus last_status_;
  sensor_msgs::msg::PointCloud2 last_cloud_;
  pid_t child_pid_ = -1;
};

TEST(TerrainExtFineGround, PartialMasksKeepLocalAndFarUnknownAndExpireWithLocalEvidence)
{
  TerrainExtHarness harness;
  harness.filtered_ = harness.mask_unknown_ = true;
  ASSERT_TRUE(harness.start());
  harness.local_partial_ = harness.far_unknown_ = true;
  harness.drive(100, 105, 102, true);
  ASSERT_TRUE(harness.status().output_valid);
  ASSERT_TRUE(harness.receivedCloud());
  EXPECT_FALSE(harness.status().ground_valid);
  EXPECT_TRUE(harness.status().partial_output);
  const auto & bounds = harness.status().unknown_bounds;
  ASSERT_EQ(bounds.size(), 8u);
  bool local = false, far = false;
  for (size_t i = 0; i < bounds.size(); i += 4) {
    local |= bounds[i] <= 1.5F && bounds[i+2] >= 1.5F && bounds[i+1] <= 0 && bounds[i+3] >= 0;
    far |= bounds[i] <= 5.F && bounds[i+2] >= 5.F && bounds[i+1] <= 1.6F && bounds[i+3] >= 1.6F;
  }
  EXPECT_TRUE(local); EXPECT_TRUE(far);
  EXPECT_EQ(terrain_analysis::stampToNs(harness.status().valid_until), 10250000000LL);
  harness.drive(103, 104, 104, true);  // Equality expires local geometry AND mask.
  EXPECT_FALSE(harness.status().output_valid);
  EXPECT_FALSE(harness.status().partial_output);
  EXPECT_FALSE(harness.receivedCloud());
}

TEST(TerrainExtFineGround, CompleteNearOnlyFineCloudAllowsEmptyFarField)
{
  TerrainExtHarness harness;
  harness.filtered_ = true;
  ASSERT_TRUE(harness.start());
  harness.fine_near_only_ = true;
  harness.drive(100, 105, 102, true);
  ASSERT_TRUE(harness.status().output_valid);
  EXPECT_TRUE(harness.status().ground_valid);
  EXPECT_FALSE(harness.status().partial_output);
  ASSERT_TRUE(harness.receivedCloud());
  std::vector<terrain_analysis::OutputPoint> output;
  ASSERT_TRUE(terrain_analysis::parseTimedCloud(harness.cloud(), output));
  ASSERT_EQ(output.size(), 1u);
  EXPECT_FLOAT_EQ(output.front().x, 1.0F);
  EXPECT_EQ(terrain_analysis::stampToNs(harness.status().valid_until), 10500000000LL);
}

TEST(TerrainExtFineGround, UsesCurrentFineGroundAndPropagatesItsEarlierDeadline)
{
  TerrainExtHarness harness;
  harness.filtered_ = true;
  ASSERT_TRUE(harness.start());
  harness.drive(100, 105, 102, true);
  ASSERT_TRUE(harness.status().output_valid);
  ASSERT_TRUE(harness.receivedCloud());
  EXPECT_EQ(terrain_analysis::stampToNs(harness.status().valid_until), 10250000000LL);
  std::vector<terrain_analysis::OutputPoint> output;
  ASSERT_TRUE(terrain_analysis::parseTimedCloud(harness.cloud(), output));
  size_t obstacles = 0;
  for (const auto & point : output) {
    if (point.x > 4.0F && point.intensity > 0.10F) {
      ++obstacles;
      EXPECT_EQ(point.source_time_ns, 10250000000LL);
    }
  }
  EXPECT_GT(obstacles, 0u);

  harness.fine_ground_ = false;
  harness.drive(103, 108, 104, true);
  EXPECT_FALSE(harness.status().output_valid);
  EXPECT_FALSE(harness.status().ground_valid);
  EXPECT_EQ(harness.status().diagnostic, "ground_support_missing");
  EXPECT_FALSE(harness.receivedCloud());
}

// A1.5 算术反例：来源 9.6 s（到期 10.1 s），local 10.0 s 发布，ext 10.2 s 复用：
// 帧龄 0.2 s 满足 0.3 s 新鲜度门，但成员已过期——必须阻止且本帧不可用。
TEST(TerrainExtNearFieldMerge, ExpiredLocalMemberIsRejectedAtExtWatermark)
{
  TerrainExtHarness harness;
  ASSERT_TRUE(harness.start()) << "UUT 启动失败";

  // 新鲜成员：到期 10.3 s > ext 水位 10.2 s，必须保留。
  harness.drive(100, 103, 102, true);
  EXPECT_EQ(harness.status().diagnostic, "ok");
  EXPECT_TRUE(harness.status().output_valid);
  EXPECT_TRUE(harness.receivedCloud()) << "新鲜近场成员应进入输出";

  // 过期成员：到期 10.1 s <= ext 水位 10.2 s。帧龄仅 0.2 s 仍须拒绝。
  harness.drive(100, 101, 102, true);
  EXPECT_FALSE(harness.status().output_valid) << "过期近场成员不得进入输出";
  EXPECT_EQ(harness.status().diagnostic, "local_members_expired");
  EXPECT_FALSE(harness.receivedCloud()) << "不能把缺失近场发成空闲";
}

TEST(TerrainExtNearFieldMerge, AllExpiredLocalMembersAreRejectedAtExtWatermark)
{
  TerrainExtHarness harness;
  ASSERT_TRUE(harness.start()) << "UUT 启动失败";

  // Both encoded member deadlines are behind the ext watermark.  Keep the
  // aggregate status deadline in the future so the member-level checks, not
  // only the status-level freshness gate, prove the rejection.
  harness.drive(101, 104, 103, true, true, true, false, {101, 102});
  EXPECT_FALSE(harness.status().output_valid);
  EXPECT_EQ(harness.status().diagnostic, "local_members_expired");
  EXPECT_EQ(harness.status().output_points, 0U);
  EXPECT_FALSE(harness.receivedCloud()) << "全过期近场不得被替换为空闲输出";
}// 状态未与数据配对：明确拒绝，不静默退回只看帧戳。
TEST(TerrainExtNearFieldMerge, UnpairedLocalStatusIsRejected)
{
  TerrainExtHarness harness;
  ASSERT_TRUE(harness.start()) << "UUT 启动失败";

  harness.drive(100, 103, 102, false);
  EXPECT_FALSE(harness.status().output_valid);
  EXPECT_EQ(harness.status().diagnostic, "local_status_unpaired");
  EXPECT_FALSE(harness.receivedCloud());
}

// 旧版 local 输出缺少 t_sec/t_nsec：明确拒绝合并。
TEST(TerrainExtNearFieldMerge, LegacyLocalCloudWithoutTimeFieldsIsRejected)
{
  TerrainExtHarness harness;
  ASSERT_TRUE(harness.start()) << "UUT 启动失败";

  harness.drive(100, 103, 102, true, false);
  EXPECT_FALSE(harness.status().output_valid);
  EXPECT_EQ(harness.status().diagnostic, "local_terrain_stale");
  EXPECT_FALSE(harness.receivedCloud());
}

// local 地面失效（严格门）：ext 报告不可用。
TEST(TerrainExtNearFieldMerge, LocalGroundInvalidPausesExtInStrictMode)
{
  TerrainExtHarness harness;
  ASSERT_TRUE(harness.start()) << "UUT 启动失败";

  harness.drive(100, 103, 102, true, true, false);
  EXPECT_FALSE(harness.status().ground_valid);
  EXPECT_FALSE(harness.status().output_valid);
  EXPECT_EQ(harness.status().diagnostic, "local_ground_invalid");
  EXPECT_FALSE(harness.receivedCloud());
}

TEST(TerrainExtNearFieldMerge, HealthyEmptyLocalIsExplicitlyReported)
{
  TerrainExtHarness harness;
  ASSERT_TRUE(harness.start()) << "UUT 启动失败";

  // A paired, healthy, complete empty local cloud is an explicit empty
  // observation—not stale/missing evidence and not a fabricated obstacle.
  harness.drive(100, 103, 102, true, true, true, true);
  EXPECT_TRUE(harness.status().ground_valid);
  EXPECT_TRUE(harness.status().output_valid);
  EXPECT_EQ(harness.status().diagnostic, "ok_near_field_empty");
  EXPECT_EQ(harness.status().input_points, 0U);
  EXPECT_EQ(harness.status().output_points, 0U);
  EXPECT_TRUE(harness.receivedCloud());
  EXPECT_GT(
    terrain_analysis::stampToNs(harness.status().valid_until),
    terrain_analysis::stampToNs(harness.status().watermark));
}

TEST(TerrainExtNearFieldMerge, EmptyLocalWithExpiredDeadlineFailsClosed)
{
  TerrainExtHarness harness;
  ASSERT_TRUE(harness.start()) << "UUT 启动失败";

  // An empty cloud is healthy only while its paired evidence deadline is
  // still usable at the ext consumer watermark.  Equality is expired.
  harness.drive(100, 102, 102, true, true, true, true);
  EXPECT_FALSE(harness.status().ground_valid);
  EXPECT_FALSE(harness.status().output_valid);
  EXPECT_EQ(harness.status().diagnostic, "local_ground_invalid");
  EXPECT_FALSE(harness.receivedCloud());
}
// shadow 模式（strict_validity=false）：local 地面失效不暂停发布，状态如实上报。
TEST(TerrainExtNearFieldMerge, ShadowModeContinuesPublishingOnLocalGroundInvalid)
{
  TerrainExtHarness harness;
  harness.strict_ = false;
  ASSERT_TRUE(harness.start()) << "UUT 启动失败";

  harness.drive(100, 103, 102, true, true, false);
  EXPECT_TRUE(harness.receivedCloud()) << "shadow 模式继续发布数据云";
  EXPECT_FALSE(harness.status().ground_valid) << "状态如实上报地面失效";
  EXPECT_FALSE(harness.status().output_valid);
  EXPECT_EQ(harness.status().diagnostic, "local_ground_invalid");
}

}  // namespace

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
