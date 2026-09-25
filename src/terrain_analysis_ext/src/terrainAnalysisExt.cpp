// Copyright 2024 Hongbiao Zhu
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
//
// Original work based on sensor_scan_generation package by Hongbiao Zhu.
// 2026-09-08 起为本仓 fork；2026-09-14 A 批修改。
//
// A 批修改（task-2026-09-14-near-cloud-software.md §3 A1）：
// - 每帧先删过期成员；ext 远场用自身寿命，合并近场用 local 编码的到期时刻
//   按当前发布水位逐成员复核，不把 ext 寿命套给 local 近场。
// - 地面基准有效性：所需环带内候选点的支持数 / 有限性 / 连通性不足时报告不可用；
//   conn==-1 是显式拒绝的天花板，不计为无法解释；conn==0 表示地面链缺失。
// - local 帧缺少 t_sec/t_nsec 字段或状态未配对时明确拒绝合并，不静默退回帧戳。
// - 输出附带 t_sec/t_nsec = 有效期截止时刻；状态按同一处理帧配对发布。

#include <math.h>
#include <chrono>
#include <csignal>
#include <cmath>
#include <queue>
#include <string>
#include <vector>

#include "nav_msgs/msg/odometry.hpp"
#include "pcl/point_cloud.h"
#include "pcl/point_types.h"
#include "pcl_conversions/pcl_conversions.h"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/joy.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "sentry_interfaces/msg/sensor_health.hpp"
#include "sentry_interfaces/msg/terrain_cloud_status.hpp"
#include "sentry_interfaces/terrain_coverage.hpp"
#include <set>
#include "std_msgs/msg/float32.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "tf2_ros/transform_broadcaster.h"

#include "terrain_analysis/terrain_validity.hpp"
#include "terrain_analysis/input_validity.hpp"
#include "terrain_analysis/obstacle_cloud_input.hpp"
#include "terrain_analysis/obstacle_support.hpp"

double scanVoxelSize = 0.1;
double decayTime = 10.0;
double noDecayDis = 0;
double clearingDis = 30.0;
bool clearingCloud = false;
bool useSorting = false;
double quantileZ = 0.25;
double vehicleHeight = 1.5;
int voxelPointUpdateThre = 100;
double voxelTimeUpdateThre = 2.0;
double lowerBoundZ = -1.5;
double upperBoundZ = 1.0;
double disRatioZ = 0.1;
bool checkTerrainConn = true;
double terrainUnderVehicle = -0.75;
double terrainConnThre = 0.5;
double ceilingFilteringThre = 2.0;
double localTerrainMapRadius = 4.0;
// 近场地图是独立来源，不能无限缓存后用新的 registered_scan 时间戳重新发布。
double localTerrainMapTimeout = 0.3;
double localTerrainMapTime = 0.0;
double localTerrainMapReceivedTime = 0.0;
bool localTerrainMapReceived = false;
rclcpp::Clock::SharedPtr terrainClock;
// A 批新增参数。
bool strictValidity = false;
bool maskUnknownGround = false;
terrain_analysis::InputValidity inputValidity;
terrain_analysis::ObstacleSupport obstacleSupport;
terrain_analysis::ObstacleCloudInput obstacleCloudInput;
std::string obstacleCloudMode = "legacy";
bool sourceValid = true;
std::chrono::steady_clock::time_point localWaitStart;
double groundReferenceZ = 0.0;
double groundSupportBand = 0.04;
int maxCachedMembers = 500000;
bool cacheOverflow = false;
double groundRequiredRadius = 10.0;
int groundSupportMin = 1;

// terrain voxel parameters
float terrainVoxelSize = 2.0;
int terrainVoxelShiftX = 0;
int terrainVoxelShiftY = 0;
const int terrainVoxelWidth = 41;
int terrainVoxelHalfWidth = (terrainVoxelWidth - 1) / 2;
constexpr int kTerrainVoxelNum = terrainVoxelWidth * terrainVoxelWidth;

// planar voxel parameters
float planarVoxelSize = 0.4;
const int planarVoxelWidth = 101;
int planarVoxelHalfWidth = (planarVoxelWidth - 1) / 2;
constexpr int kPlanarVoxelNum = planarVoxelWidth * planarVoxelWidth;

// A 批：成员层缓存（含折叠后的聚合，来源时间取成员最早值）。
std::vector<terrain_analysis::TerrainMember> terrainVoxelMembers[kTerrainVoxelNum];
bool terrainVoxelCollapsedOnce[kTerrainVoxelNum] = {false};
int64_t terrainVoxelLastCollapseNs[kTerrainVoxelNum] = {0};
int terrainVoxelUpdateNum[kTerrainVoxelNum] = {0};

float planarVoxelElev[kPlanarVoxelNum] = {0};
int planarVoxelConn[kPlanarVoxelNum] = {0};
int64_t planarMinSampleNs[kPlanarVoxelNum] = {0};
int64_t planarMinExpiryNs[kPlanarVoxelNum] = {0};
std::vector<float> planarPointElev[kPlanarVoxelNum];
std::queue<int> planarVoxelQueue;

int64_t laserCloudTimeNs = terrain_analysis::kInvalidTimeNs;
builtin_interfaces::msg::Time laserCloudStamp;
int64_t lastStackedNs = terrain_analysis::kInvalidTimeNs;
bool newlaserCloud = false;
uint32_t resetGeneration = 0;
bool rewindRecovery = false;
std::chrono::steady_clock::time_point obstacleWaitStart;

std::vector<terrain_analysis::TerrainMember> laserCloudCropMembers;

// local terrain 近场缓存：显式解析带到期字段，旧格式明确拒绝。
std::vector<terrain_analysis::OutputPoint> terrainCloudLocal;
builtin_interfaces::msg::Time localCloudStamp;
bool localCloudHasPoints = false;
int64_t localStatusStampNs = terrain_analysis::kInvalidTimeNs;
bool localStatusValid = false;
bool localStatusGroundValid = false;
std::vector<float> localUnknownBounds;
uint32_t localStatusGeneration = 0;
int64_t localStatusValidUntilNs = terrain_analysis::kInvalidTimeNs;
int64_t localStatusOldestNs = terrain_analysis::kInvalidTimeNs;
bool localStatusReceived = false;
uint32_t localStatusSeenGeneration = 0;
bool localStatusGenerationChanged = false;

float vehicleRoll = 0, vehiclePitch = 0, vehicleYaw = 0;
float vehicleX = 0, vehicleY = 0, vehicleZ = 0;

struct FrameStats
{
  uint32_t input_points = 0;
  uint32_t expired_removed = 0;
  uint32_t output_points = 0;
  uint32_t unexplained_points = 0;
  uint32_t ground_cells_with_points = 0;
  uint32_t ground_cells_valid = 0;
  uint32_t local_members_expired = 0;
  int64_t oldest_source_ns = terrain_analysis::kInvalidTimeNs;
  int64_t min_expiry_ns = terrain_analysis::kInvalidTimeNs;
};

// 本帧输出构造结果。
struct FrameOutput
{
  std::vector<terrain_analysis::OutputPoint> points;
  std::vector<terrain_analysis::OutputPoint> diag_points;
  std::vector<float> unknown_bounds;
  bool ground_valid = true;
  std::string ground_reason;
};

volatile std::sig_atomic_t shutdownRequested = 0;

void requestShutdown(int)
{
  shutdownRequested = 1;
}

// state estimation callback function
void odometryHandler(const nav_msgs::msg::Odometry::ConstSharedPtr odom)
{
  double roll, pitch, yaw;
  geometry_msgs::msg::Quaternion geoQuat = odom->pose.pose.orientation;
  tf2::Matrix3x3(tf2::Quaternion(geoQuat.x, geoQuat.y, geoQuat.z, geoQuat.w))
    .getRPY(roll, pitch, yaw);

  vehicleRoll = roll;
  vehiclePitch = pitch;
  vehicleYaw = yaw;
  vehicleX = odom->pose.pose.position.x;
  vehicleY = odom->pose.pose.position.y;
  vehicleZ = odom->pose.pose.position.z;
}

// registered laser scan callback function
void laserCloudHandler(const sensor_msgs::msg::PointCloud2::ConstSharedPtr laserCloud2)
{
  laserCloudTimeNs = terrain_analysis::stampToNs(laserCloud2->header.stamp);
  laserCloudStamp = laserCloud2->header.stamp;

  laserCloudCropMembers.clear();
  const auto sourceMembers = inputValidity.decode(*laserCloud2);
  for (const auto & point : sourceMembers) {

    float dis = sqrt(
      (point.x - vehicleX) * (point.x - vehicleX) + (point.y - vehicleY) * (point.y - vehicleY));
    if (point.z - vehicleZ > lowerBoundZ - disRatioZ * dis &&
      point.z - vehicleZ < upperBoundZ + disRatioZ * dis &&
      dis < terrainVoxelSize * (terrainVoxelHalfWidth + 1)) {
      laserCloudCropMembers.push_back(point);
    }
  }

  newlaserCloud = true;
  obstacleWaitStart = std::chrono::steady_clock::now();
  localWaitStart = obstacleWaitStart;
}

// local terrain cloud callback function
void terrainCloudLocalHandler(
  const sensor_msgs::msg::PointCloud2::ConstSharedPtr terrainCloudLocal2)
{
  localTerrainMapReceived = terrainCloudLocal2->header.frame_id == "odom";
  terrainCloudLocal.clear();
  localCloudHasPoints = false;
  if (!localTerrainMapReceived) {
    return;
  }
  localTerrainMapTime = rclcpp::Time(terrainCloudLocal2->header.stamp).seconds();
  localTerrainMapReceivedTime = terrainClock->now().seconds();
  // A1：必须显式解析到期字段；旧版 local 输出没有 t_sec/t_nsec，明确拒绝。
  if (!terrain_analysis::parseTimedCloud(*terrainCloudLocal2, terrainCloudLocal)) {
    localTerrainMapReceived = false;
    localCloudStamp = builtin_interfaces::msg::Time();
    RCLCPP_WARN_THROTTLE(
      rclcpp::get_logger("terrainAnalysisExt"), *terrainClock, 1000,
      "local terrain_map 缺少 t_sec/t_nsec 到期字段；拒绝近场合并，不能只看帧戳");
    return;
  }
  localCloudStamp = terrainCloudLocal2->header.stamp;
  localCloudHasPoints = !terrainCloudLocal.empty();
  if (terrain_analysis::stampToNs(localCloudStamp) == localStatusStampNs) {
    localStatusGenerationChanged = false;
  }
}

// local terrain 状态回调：与数据按同一处理帧配对。
void terrainStatusLocalHandler(
  const sentry_interfaces::msg::TerrainCloudStatus::ConstSharedPtr status)
{
  if (status->source != "terrain_analysis" || status->header.frame_id != "odom" ||
    status->watermark != status->header.stamp) {
    return;
  }
  const auto stamp = terrain_analysis::stampToNs(status->header.stamp);
  if (localStatusReceived && (status->reset_generation < localStatusSeenGeneration ||
    (status->reset_generation == localStatusSeenGeneration && stamp < localStatusStampNs))) {
    return;
  }
  if (localStatusReceived && status->reset_generation != localStatusSeenGeneration) {
    localStatusGenerationChanged = true;
    localTerrainMapReceived = false;
  }
  localStatusSeenGeneration = status->reset_generation;
  localStatusReceived = true;
  localStatusStampNs = terrain_analysis::stampToNs(status->header.stamp);
  localStatusValid = sentry_interfaces::terrainCoverageUsable(*status, maskUnknownGround);
  localStatusGroundValid = status->ground_valid && localStatusValid;
  localUnknownBounds = localStatusValid && status->partial_output ? status->unknown_bounds :
    std::vector<float>{};
  localStatusGeneration = status->reset_generation;
  localStatusValidUntilNs = terrain_analysis::stampToNs(status->valid_until);
  localStatusOldestNs = terrain_analysis::stampToNs(status->oldest_source);
}

// joystick callback function
void joystickHandler(const sensor_msgs::msg::Joy::ConstSharedPtr joy)
{
  if (joy->buttons[5] > 0.5) {
    clearingCloud = true;
  }
}

// cloud clearing callback function
void clearingHandler(const std_msgs::msg::Float32::ConstSharedPtr dis)
{
  clearingDis = dis->data;
  clearingCloud = true;
}

// 时间回退：旧缓存引用未来时间会永不过期，必须整体清除。
static void clearAllTerrainVoxels()
{
  obstacleSupport.reset();
  for (int ind = 0; ind < kTerrainVoxelNum; ind++) {
    terrainVoxelMembers[ind].clear();
    terrainVoxelUpdateNum[ind] = 0;
    terrainVoxelCollapsedOnce[ind] = false;
    terrainVoxelLastCollapseNs[ind] = 0;
  }
}

// terrain voxel roll over（与上游实现相同的四向滚动，缓存随体素移动）。
static void rollTerrainVoxels()
{
  float terrainVoxelCenX = terrainVoxelSize * terrainVoxelShiftX;
  float terrainVoxelCenY = terrainVoxelSize * terrainVoxelShiftY;

  while (vehicleX - terrainVoxelCenX < -terrainVoxelSize) {
    for (int indY = 0; indY < terrainVoxelWidth; indY++) {
      std::vector<terrain_analysis::TerrainMember> rolled =
        std::move(terrainVoxelMembers[terrainVoxelWidth * (terrainVoxelWidth - 1) + indY]);
      for (int indX = terrainVoxelWidth - 1; indX >= 1; indX--) {
        terrainVoxelMembers[terrainVoxelWidth * indX + indY] =
          std::move(terrainVoxelMembers[terrainVoxelWidth * (indX - 1) + indY]);
      }
      terrainVoxelMembers[indY] = std::move(rolled);
      terrainVoxelMembers[indY].clear();
    }
    terrainVoxelShiftX--;
    terrainVoxelCenX = terrainVoxelSize * terrainVoxelShiftX;
  }

  while (vehicleX - terrainVoxelCenX > terrainVoxelSize) {
    for (int indY = 0; indY < terrainVoxelWidth; indY++) {
      std::vector<terrain_analysis::TerrainMember> rolled =
        std::move(terrainVoxelMembers[indY]);
      for (int indX = 0; indX < terrainVoxelWidth - 1; indX++) {
        terrainVoxelMembers[terrainVoxelWidth * indX + indY] =
          std::move(terrainVoxelMembers[terrainVoxelWidth * (indX + 1) + indY]);
      }
      terrainVoxelMembers[terrainVoxelWidth * (terrainVoxelWidth - 1) + indY] =
        std::move(rolled);
      terrainVoxelMembers[terrainVoxelWidth * (terrainVoxelWidth - 1) + indY].clear();
    }
    terrainVoxelShiftX++;
    terrainVoxelCenX = terrainVoxelSize * terrainVoxelShiftX;
  }

  while (vehicleY - terrainVoxelCenY < -terrainVoxelSize) {
    for (int indX = 0; indX < terrainVoxelWidth; indX++) {
      std::vector<terrain_analysis::TerrainMember> rolled =
        std::move(terrainVoxelMembers[terrainVoxelWidth * indX + (terrainVoxelWidth - 1)]);
      for (int indY = terrainVoxelWidth - 1; indY >= 1; indY--) {
        terrainVoxelMembers[terrainVoxelWidth * indX + indY] =
          std::move(terrainVoxelMembers[terrainVoxelWidth * indX + (indY - 1)]);
      }
      terrainVoxelMembers[terrainVoxelWidth * indX] = std::move(rolled);
      terrainVoxelMembers[terrainVoxelWidth * indX].clear();
    }
    terrainVoxelShiftY--;
    terrainVoxelCenY = terrainVoxelSize * terrainVoxelShiftY;
  }

  while (vehicleY - terrainVoxelCenY > terrainVoxelSize) {
    for (int indX = 0; indX < terrainVoxelWidth; indX++) {
      std::vector<terrain_analysis::TerrainMember> rolled =
        std::move(terrainVoxelMembers[terrainVoxelWidth * indX]);
      for (int indY = 0; indY < terrainVoxelWidth - 1; indY++) {
        terrainVoxelMembers[terrainVoxelWidth * indX + indY] =
          std::move(terrainVoxelMembers[terrainVoxelWidth * indX + (indY + 1)]);
      }
      terrainVoxelMembers[terrainVoxelWidth * indX + (terrainVoxelWidth - 1)] =
        std::move(rolled);
      terrainVoxelMembers[terrainVoxelWidth * indX + (terrainVoxelWidth - 1)].clear();
    }
    terrainVoxelShiftY++;
    terrainVoxelCenY = terrainVoxelSize * terrainVoxelShiftY;
  }
}

// A1.2：每帧先删过期成员（ext 远场自身寿命）。
static uint32_t expireOutdatedMembers(int64_t watermark_ns, int64_t decay_ns)
{
  uint32_t removed = 0;
  for (int ind = 0; ind < kTerrainVoxelNum; ind++) {
    std::vector<terrain_analysis::TerrainMember> & members = terrainVoxelMembers[ind];
    if (members.empty()) {
      continue;
    }
    std::vector<terrain_analysis::TerrainMember> kept;
    kept.reserve(members.size());
    for (const terrain_analysis::TerrainMember & member : members) {
      const int64_t age_ns = watermark_ns - member.source_time_ns;
      const float dis = sqrt(
        (member.x - vehicleX) * (member.x - vehicleX) +
        (member.y - vehicleY) * (member.y - vehicleY));
      // 严格有效期：age >= decay 即过期，保证发布水位 < valid_until（§7 整数截止边界）。
      const bool expired = age_ns >= decay_ns && !(dis < noDecayDis);
      const bool cleared = clearingCloud && dis < clearingDis;
      if (expired || cleared) {
        removed++;
      } else {
        kept.push_back(member);
      }
    }
    if (kept.size() != members.size()) {
      members.swap(kept);
    }
  }
  return removed;
}

// 堆叠本帧新成员（重复戳由调用方先行拒绝）。
static void stackCropMembersIntoVoxels()
{
  for (const terrain_analysis::TerrainMember & member : laserCloudCropMembers) {
    int indX = static_cast<int>(
      (member.x - vehicleX + terrainVoxelSize / 2) / terrainVoxelSize) +
      terrainVoxelHalfWidth;
    int indY = static_cast<int>(
      (member.y - vehicleY + terrainVoxelSize / 2) / terrainVoxelSize) +
      terrainVoxelHalfWidth;

    if (member.x - vehicleX + terrainVoxelSize / 2 < 0) indX--;
    if (member.y - vehicleY + terrainVoxelSize / 2 < 0) indY--;

    if (indX >= 0 && indX < terrainVoxelWidth && indY >= 0 && indY < terrainVoxelWidth) {
      terrainVoxelMembers[terrainVoxelWidth * indX + indY].push_back(member);
      terrainVoxelUpdateNum[terrainVoxelWidth * indX + indY]++;
    }
  }
}

// 平面格统计：z 窗口样本的 3x3 扩散（与上游实现一致），另记最早样本时间。
static void accumulatePlanarStatistics(
  const std::vector<terrain_analysis::TerrainMember> & terrainMembers, int64_t decay_ns)
{
  for (int i = 0; i < kPlanarVoxelNum; i++) {
    planarVoxelElev[i] = 0;
    planarVoxelConn[i] = 0;
    planarPointElev[i].clear();
    planarMinSampleNs[i] = terrain_analysis::kInvalidTimeNs;
    planarMinExpiryNs[i] = terrain_analysis::kInvalidTimeNs;
  }

  for (size_t i = 0; i < terrainMembers.size(); i++) {
    const terrain_analysis::TerrainMember & point = terrainMembers[i];
    float dis = sqrt(
      (point.x - vehicleX) * (point.x - vehicleX) +
      (point.y - vehicleY) * (point.y - vehicleY));
    if (point.z - vehicleZ > lowerBoundZ - disRatioZ * dis &&
      point.z - vehicleZ < upperBoundZ + disRatioZ * dis &&
      (!strictValidity || std::abs(point.z - groundReferenceZ) <= groundSupportBand)) {
      int indX = static_cast<int>(
        (point.x - vehicleX + planarVoxelSize / 2) / planarVoxelSize) +
        planarVoxelHalfWidth;
      int indY = static_cast<int>(
        (point.y - vehicleY + planarVoxelSize / 2) / planarVoxelSize) +
        planarVoxelHalfWidth;

      if (point.x - vehicleX + planarVoxelSize / 2 < 0) indX--;
      if (point.y - vehicleY + planarVoxelSize / 2 < 0) indY--;

      for (int dX = -1; dX <= 1; dX++) {
        for (int dY = -1; dY <= 1; dY++) {
          if (indX + dX >= 0 && indX + dX < planarVoxelWidth && indY + dY >= 0 &&
            indY + dY < planarVoxelWidth) {
            const int ind = planarVoxelWidth * (indX + dX) + indY + dY;
            planarPointElev[ind].push_back(point.z);
            if (planarMinSampleNs[ind] == terrain_analysis::kInvalidTimeNs ||
              point.source_time_ns < planarMinSampleNs[ind]) {
              planarMinSampleNs[ind] = point.source_time_ns;
            }
            planarMinExpiryNs[ind] = terrain_analysis::earlierValidTime(
              planarMinExpiryNs[ind], terrain_analysis::memberExpiry(point, decay_ns));
          }
        }
      }
    }
  }
}

// 地面估计（分位数 / 最低值，与上游实现一致）。
static void estimateGroundElevation()
{
  if (useSorting) {
    for (int i = 0; i < kPlanarVoxelNum; i++) {
      int planarPointElevSize = planarPointElev[i].size();
      if (planarPointElevSize > 0) {
        sort(planarPointElev[i].begin(), planarPointElev[i].end());

        int quantileID = static_cast<int>(quantileZ * planarPointElevSize);
        if (quantileID < 0)
          quantileID = 0;
        else if (quantileID >= planarPointElevSize)
          quantileID = planarPointElevSize - 1;

        planarVoxelElev[i] = planarPointElev[i][quantileID];
      }
    }
  } else {
    for (int i = 0; i < kPlanarVoxelNum; i++) {
      int planarPointElevSize = planarPointElev[i].size();
      if (planarPointElevSize > 0) {
        float minZ = 1000.0;
        int minID = -1;
        for (int j = 0; j < planarPointElevSize; j++) {
          if (planarPointElev[i][j] < minZ) {
            minZ = planarPointElev[i][j];
            minID = j;
          }
        }

        if (minID != -1) {
          planarVoxelElev[i] = planarPointElev[i][minID];
        }
      }
    }
  }
}

// 地形连通性 BFS（与上游实现一致）：车底格无样本时用显式假设种子，
// 该格不算可验证地面支持，但保持既有几何行为。
static void checkTerrainConnectivity()
{
  int ind = planarVoxelWidth * planarVoxelHalfWidth + planarVoxelHalfWidth;
  if (planarPointElev[ind].size() == 0) {
    planarVoxelElev[ind] = vehicleZ + terrainUnderVehicle;
  }

  planarVoxelQueue.push(ind);
  planarVoxelConn[ind] = 1;
  while (!planarVoxelQueue.empty()) {
    int front = planarVoxelQueue.front();
    planarVoxelConn[front] = 2;
    planarVoxelQueue.pop();

    int indX = static_cast<int>(front / planarVoxelWidth);
    int indY = front % planarVoxelWidth;
    for (int dX = -10; dX <= 10; dX++) {
      for (int dY = -10; dY <= 10; dY++) {
        if (indX + dX >= 0 && indX + dX < planarVoxelWidth && indY + dY >= 0 &&
          indY + dY < planarVoxelWidth) {
          ind = planarVoxelWidth * (indX + dX) + indY + dY;
          if (planarVoxelConn[ind] == 0 && planarPointElev[ind].size() > 0) {
            if (fabs(planarVoxelElev[front] - planarVoxelElev[ind]) < terrainConnThre) {
              planarVoxelQueue.push(ind);
              planarVoxelConn[ind] = 1;
            } else if (fabs(planarVoxelElev[front] - planarVoxelElev[ind]) >
              ceilingFilteringThre) {
              planarVoxelConn[ind] = -1;
            }
          }
        }
      }
    }
  }
}

// A1.7/A1.8：远场输出构造与地面基准有效性。
// conn==-1 是显式天花板拒绝（既有功能），不算无法解释；conn==0 是地面链缺失。
static FrameOutput buildFarFieldOutput(
  const std::vector<terrain_analysis::TerrainMember> & terrainMembers, int64_t decay_ns,
  FrameStats & stats)
{
  FrameOutput result;
  std::set<int> unknownCells;

  for (size_t i = 0; i < terrainMembers.size(); i++) {
    const terrain_analysis::TerrainMember & point = terrainMembers[i];
    float dis = sqrt(
      (point.x - vehicleX) * (point.x - vehicleX) +
      (point.y - vehicleY) * (point.y - vehicleY));
    if (!(point.z - vehicleZ > lowerBoundZ - disRatioZ * dis &&
      point.z - vehicleZ < upperBoundZ + disRatioZ * dis)) {
      continue;
    }
    if (dis <= localTerrainMapRadius) {
      // 近场由 local terrain 负责；ext 不重复判定（A1.6）。
      continue;
    }

    int indX = static_cast<int>(
      (point.x - vehicleX + planarVoxelSize / 2) / planarVoxelSize) +
      planarVoxelHalfWidth;
    int indY = static_cast<int>(
      (point.y - vehicleY + planarVoxelSize / 2) / planarVoxelSize) +
      planarVoxelHalfWidth;
    if (point.x - vehicleX + planarVoxelSize / 2 < 0) indX--;
    if (point.y - vehicleY + planarVoxelSize / 2 < 0) indY--;
    if (indX < 0 || indX >= planarVoxelWidth || indY < 0 || indY >= planarVoxelWidth) {
      continue;
    }
    const int ind = planarVoxelWidth * indX + indY;

    const bool inRequiredRegion = dis <= groundRequiredRadius;
    if (inRequiredRegion) {
      const bool support_ok = terrain_analysis::groundEstimateValid(
        static_cast<int>(planarPointElev[ind].size()), groundSupportMin, planarVoxelElev[ind]);
      const bool conn_ok = !checkTerrainConn || planarVoxelConn[ind] == 2 ||
        planarVoxelConn[ind] == -1;
      stats.ground_cells_with_points++;
      if (support_ok && conn_ok) {
        stats.ground_cells_valid++;
      } else {
        stats.unexplained_points++;
        if (maskUnknownGround) {
          if (unknownCells.insert(ind).second) {
            sentry_interfaces::appendUnknownBounds(result.unknown_bounds,
              vehicleX + (indX-planarVoxelHalfWidth)*planarVoxelSize,
              vehicleY + (indY-planarVoxelHalfWidth)*planarVoxelSize, planarVoxelSize);
          }
          stats.min_expiry_ns = terrain_analysis::earlierValidTime(
            stats.min_expiry_ns, terrain_analysis::memberExpiry(point, decay_ns));
          stats.oldest_source_ns = terrain_analysis::earlierValidTime(
            stats.oldest_source_ns, point.source_time_ns);
        }
        result.ground_valid = false;
        if (result.ground_reason.empty()) {
          result.ground_reason = support_ok ? "ground_chain_missing" : "ground_support_missing";
        }
        terrain_analysis::OutputPoint diag;
        diag.origin = point.origin;
      diag.x = point.x;
        diag.y = point.y;
        diag.z = point.z;
        diag.intensity = 0.0f;
        diag.source_time_ns = terrain_analysis::memberExpiry(point, decay_ns);
        result.diag_points.push_back(diag);
        continue;
      }
    }

    float disZ = fabs(point.z - planarVoxelElev[ind]);
    if (disZ < vehicleHeight && (planarVoxelConn[ind] == 2 || !checkTerrainConn)) {
      terrain_analysis::OutputPoint out;
      out.origin = point.origin;
      out.x = point.x;
      out.y = point.y;
      out.z = point.z;
      out.intensity = disZ;
      int64_t expiry = terrain_analysis::memberExpiry(point, decay_ns);
      if (planarMinSampleNs[ind] != terrain_analysis::kInvalidTimeNs) {
        const int64_t groundExpiry = planarMinExpiryNs[ind];
        if (groundExpiry < expiry) expiry = groundExpiry;
      }
      out.source_time_ns = expiry;
      result.points.push_back(out);
      result.diag_points.push_back(out);
      stats.output_points++;
      if (stats.oldest_source_ns == terrain_analysis::kInvalidTimeNs ||
        point.source_time_ns < stats.oldest_source_ns) {
        stats.oldest_source_ns = point.source_time_ns;
      }
      if (stats.min_expiry_ns == terrain_analysis::kInvalidTimeNs ||
        out.source_time_ns < stats.min_expiry_ns) {
        stats.min_expiry_ns = out.source_time_ns;
      }
    }
  }

  return result;
}

// A1.5：按当前发布水位逐成员复核 local 编码的到期时刻后合并近场。
// 返回 false 表示近场借用聚合全部到期且 ext 无法从成员重算（本帧不可用）。
static bool mergeLocalNearField(int64_t watermark_ns, FrameOutput & result, FrameStats & stats)
{
  uint32_t valid_local = 0;
  for (const terrain_analysis::OutputPoint & point : terrainCloudLocal) {
    float dis = sqrt(
      (point.x - vehicleX) * (point.x - vehicleX) +
      (point.y - vehicleY) * (point.y - vehicleY));
    if (dis > localTerrainMapRadius) {
      continue;
    }
    if (point.source_time_ns <= watermark_ns) {
      // 已到期：不能把过期聚合带进输出，也不能刷新其寿命。
      stats.local_members_expired++;
      continue;
    }
    result.points.push_back(point);
    result.diag_points.push_back(point);
    stats.output_points++;
    valid_local++;
    // local 成员的真实来源时间由 local 状态携带；不能用 ext 的 decayTime 反推。
    if (localStatusOldestNs != terrain_analysis::kInvalidTimeNs &&
      (stats.oldest_source_ns == terrain_analysis::kInvalidTimeNs ||
      localStatusOldestNs < stats.oldest_source_ns)) {
      stats.oldest_source_ns = localStatusOldestNs;
    }
    if (stats.min_expiry_ns == terrain_analysis::kInvalidTimeNs ||
      point.source_time_ns < stats.min_expiry_ns) {
      stats.min_expiry_ns = point.source_time_ns;
    }
  }
  if (stats.local_members_expired > 0 || (localCloudHasPoints && valid_local == 0)) {
    return false;
  }
  if (localStatusValidUntilNs != terrain_analysis::kInvalidTimeNs) {
    if (stats.min_expiry_ns == terrain_analysis::kInvalidTimeNs ||
      localStatusValidUntilNs < stats.min_expiry_ns) {
      stats.min_expiry_ns = localStatusValidUntilNs;
    }
  }
  return true;
}

int main(int argc, char ** argv)
{
  rclcpp::init(
    argc, argv, rclcpp::InitOptions(), rclcpp::SignalHandlerOptions::None);
  std::signal(SIGINT, requestShutdown);
  std::signal(SIGTERM, requestShutdown);
  auto nh = rclcpp::Node::make_shared("terrainAnalysisExt");
  inputValidity.configure(nh);
  terrainClock = nh->get_clock();

  nh->declare_parameter<double>("scanVoxelSize", scanVoxelSize);
  nh->declare_parameter<double>("decayTime", decayTime);
  nh->declare_parameter<double>("noDecayDis", noDecayDis);
  nh->declare_parameter<double>("clearingDis", clearingDis);
  nh->declare_parameter<bool>("useSorting", useSorting);
  nh->declare_parameter<double>("quantileZ", quantileZ);
  nh->declare_parameter<double>("vehicleHeight", vehicleHeight);
  nh->declare_parameter<int>("voxelPointUpdateThre", voxelPointUpdateThre);
  nh->declare_parameter<double>("voxelTimeUpdateThre", voxelTimeUpdateThre);
  nh->declare_parameter<double>("lowerBoundZ", lowerBoundZ);
  nh->declare_parameter<double>("upperBoundZ", upperBoundZ);
  nh->declare_parameter<double>("disRatioZ", disRatioZ);
  nh->declare_parameter<bool>("checkTerrainConn", checkTerrainConn);
  nh->declare_parameter<double>("terrainUnderVehicle", terrainUnderVehicle);
  nh->declare_parameter<double>("terrainConnThre", terrainConnThre);
  nh->declare_parameter<double>("ceilingFilteringThre", ceilingFilteringThre);
  nh->declare_parameter<double>("localTerrainMapRadius", localTerrainMapRadius);
  nh->declare_parameter<double>("localTerrainMapTimeout", localTerrainMapTimeout);
  nh->declare_parameter<bool>("strict_validity", strictValidity);
  nh->declare_parameter<double>("ground_required_radius", groundRequiredRadius);
  nh->declare_parameter<double>("ground_reference_z", groundReferenceZ);
  nh->declare_parameter<double>("ground_support_band", groundSupportBand);
  nh->declare_parameter<int>("max_cached_members", maxCachedMembers);
  nh->declare_parameter<int>("ground_support_min", groundSupportMin);

  nh->get_parameter("scanVoxelSize", scanVoxelSize);
  nh->get_parameter("decayTime", decayTime);
  nh->get_parameter("noDecayDis", noDecayDis);
  nh->get_parameter("clearingDis", clearingDis);
  nh->get_parameter("useSorting", useSorting);
  nh->get_parameter("quantileZ", quantileZ);
  nh->get_parameter("vehicleHeight", vehicleHeight);
  nh->get_parameter("voxelPointUpdateThre", voxelPointUpdateThre);
  nh->get_parameter("voxelTimeUpdateThre", voxelTimeUpdateThre);
  nh->get_parameter("lowerBoundZ", lowerBoundZ);
  nh->get_parameter("upperBoundZ", upperBoundZ);
  nh->get_parameter("disRatioZ", disRatioZ);
  nh->get_parameter("checkTerrainConn", checkTerrainConn);
  nh->get_parameter("terrainUnderVehicle", terrainUnderVehicle);
  nh->get_parameter("terrainConnThre", terrainConnThre);
  nh->get_parameter("ceilingFilteringThre", ceilingFilteringThre);
  nh->get_parameter("localTerrainMapRadius", localTerrainMapRadius);
  nh->get_parameter("localTerrainMapTimeout", localTerrainMapTimeout);
  nh->get_parameter("strict_validity", strictValidity);
  nh->get_parameter("ground_required_radius", groundRequiredRadius);
  nh->get_parameter("ground_reference_z", groundReferenceZ);
  nh->get_parameter("ground_support_band", groundSupportBand);
  nh->get_parameter("max_cached_members", maxCachedMembers);
  if (!std::isfinite(groundReferenceZ) || !std::isfinite(groundSupportBand) ||
    groundSupportBand <= 0.0 || maxCachedMembers <= 0) {
    RCLCPP_FATAL(nh->get_logger(), "Invalid ground support / member cache limits");
    return 1;
  }
  nh->get_parameter("ground_support_min", groundSupportMin);
  if (!std::isfinite(localTerrainMapTimeout) || localTerrainMapTimeout <= 0.0) {
    RCLCPP_FATAL(nh->get_logger(), "localTerrainMapTimeout 必须是有限正数");
    return 1;
  }
  if (!std::isfinite(decayTime) || decayTime <= 0.0) {
    RCLCPP_FATAL(nh->get_logger(), "decayTime 必须是有限正数");
    return 1;
  }
  if (!std::isfinite(groundRequiredRadius) || groundRequiredRadius <= localTerrainMapRadius) {
    RCLCPP_FATAL(
      nh->get_logger(),
      "ground_required_radius 必须是有限正数且大于 localTerrainMapRadius（近场由 local 负责）");
    return 1;
  }
  if (strictValidity) {
    // 计划 §3 A3.5：严格模式要求 noDecayDis=0。
    if (!std::isfinite(noDecayDis) || noDecayDis > 0.0) {
      RCLCPP_FATAL(nh->get_logger(), "strict_validity=true 要求 noDecayDis=0");
      return 1;
    }
  }

  obstacleCloudMode = nh->declare_parameter<std::string>("obstacle_cloud_mode", "legacy");
  if (obstacleCloudMode != "legacy" && obstacleCloudMode != "shadow" &&
    obstacleCloudMode != "filtered") {
    RCLCPP_FATAL(nh->get_logger(), "obstacle_cloud_mode must be legacy/shadow/filtered");
    return 1;
  }
  maskUnknownGround = nh->declare_parameter<bool>("mask_unknown_ground", false);
  if (maskUnknownGround && (!strictValidity || obstacleCloudMode != "filtered")) {
    throw std::invalid_argument("mask_unknown_ground requires strict filtered input");
  }
  obstacleCloudInput.configure(nh, obstacleCloudMode != "legacy");
  obstacleSupport.configure(
    nh, scanVoxelSize, inputValidity.measurement, obstacleCloudMode != "legacy");
  if (obstacleCloudMode == "filtered" && obstacleSupport.mode == "off") {
    RCLCPP_FATAL(
      nh->get_logger(),
      "obstacle_cloud_mode=filtered requires obstacle_support_mode != off");
    return 1;
  }
  auto pubCandidates = nh->create_publisher<sensor_msgs::msg::PointCloud2>(
    "terrain_candidates_ext", 5);
  auto pubObstacleShadow = nh->create_publisher<sensor_msgs::msg::PointCloud2>(
    "terrain_obstacles_shadow_ext", 5);
  const int64_t decayTimeNs = static_cast<int64_t>(decayTime * 1e9);

  auto subOdometry = nh->create_subscription<nav_msgs::msg::Odometry>(
    "lidar_odometry", 5, odometryHandler);

  auto subLaserCloud = nh->create_subscription<sensor_msgs::msg::PointCloud2>(
    "registered_scan", 5, laserCloudHandler);

  auto subJoystick = nh->create_subscription<sensor_msgs::msg::Joy>("joy", 5, joystickHandler);

  auto subClearing = nh->create_subscription<std_msgs::msg::Float32>(
    "cloud_clearing", 5, clearingHandler);

  auto subTerrainCloudLocal = nh->create_subscription<sensor_msgs::msg::PointCloud2>(
    "terrain_map", 2, terrainCloudLocalHandler);

  auto subTerrainStatusLocal =
    nh->create_subscription<sentry_interfaces::msg::TerrainCloudStatus>(
    "terrain_map_status", 5, terrainStatusLocalHandler);

  auto pubTerrainCloud = nh->create_publisher<sensor_msgs::msg::PointCloud2>("terrain_map_ext", 2);
  auto pubDiagCloud =
    nh->create_publisher<sensor_msgs::msg::PointCloud2>("terrain_map_ext_diag", 2);
  auto pubStatus = nh->create_publisher<sentry_interfaces::msg::TerrainCloudStatus>(
    "terrain_map_ext_status", 5);
  auto pubHealth =
    nh->create_publisher<sentry_interfaces::msg::SensorHealth>("terrain_map_ext_health", 5);

  rclcpp::Rate rate(100);
  while (rclcpp::ok() && !shutdownRequested) {
    rclcpp::spin_some(nh);

    if (newlaserCloud) {
      if (inputValidity.waiting()) {continue;}
      sourceValid = inputValidity.usable(nh->now().nanoseconds());
      if (!sourceValid) {laserCloudCropMembers.clear();}
      if (obstacleCloudMode == "filtered" && sourceValid &&
        !obstacleCloudInput.ready(laserCloudTimeNs) &&
        std::chrono::duration<double>(std::chrono::steady_clock::now() - obstacleWaitStart).count() <
        obstacleCloudInput.maxWaitSeconds()) {
        continue;
      }
      if (sourceValid && inputValidity.measurement && resetGeneration != inputValidity.generation) {
        clearAllTerrainVoxels();
        resetGeneration = inputValidity.generation;
      }
      // Local and ext see the same registered frame, but local needs time to
      // finish. Give its exact pair a bounded chance to arrive before borrowing
      // an older pair (which must still satisfy the per-member expiry checks).
      if (strictValidity && localStatusStampNs < laserCloudTimeNs &&
        std::chrono::steady_clock::now() - localWaitStart < std::chrono::milliseconds(50)) {
        continue;
      }
      newlaserCloud = false;
      const auto process_start = std::chrono::steady_clock::now();
      terrain_analysis::ObstacleCloudFrame fineFrame;
      if (obstacleCloudMode != "legacy") {
        fineFrame = obstacleCloudInput.take(laserCloudTimeNs);
      }
      FrameStats stats;
      rewindRecovery = false;
      std::string pauseReason;

      // 近场来源三重门：新鲜度（既有）、状态配对（A1）、地面状态（A1 严格门）。
      const double local_age = laserCloudTimeNs * 1e-9 - localTerrainMapTime;
      const double receipt_age = terrainClock->now().seconds() - localTerrainMapReceivedTime;
      const bool local_fresh = localTerrainMapReceived && std::isfinite(local_age) &&
        local_age >= 0.0 && local_age <= localTerrainMapTimeout && std::isfinite(receipt_age) &&
        receipt_age >= 0.0 && receipt_age <= localTerrainMapTimeout;
      const bool local_paired = local_fresh && localStatusReceived &&
        localStatusStampNs == terrain_analysis::stampToNs(localCloudStamp) &&
        !localStatusGenerationChanged;
      const int64_t consume_now_ns = terrainClock->now().nanoseconds();
      const bool local_status_ok = local_paired && localStatusValid &&
        localStatusValidUntilNs > std::max(laserCloudTimeNs, consume_now_ns);

      if (!local_fresh) {
        pauseReason = "local_terrain_stale";
      } else if (!local_paired) {
        pauseReason = "local_status_unpaired";
      }
      // local 地面状态不满足属于 A 严格门：shadow 模式继续合并但状态如实上报。

      // 时间回退：清缓存并升代次。
      if (lastStackedNs != terrain_analysis::kInvalidTimeNs && laserCloudTimeNs < lastStackedNs) {
        clearAllTerrainVoxels();
        resetGeneration++;
        rewindRecovery = true;
        localStatusGenerationChanged = false;
        RCLCPP_WARN(
          nh->get_logger(),
          "registered_scan 时间回退（%.3f s < %.3f s）：清除 ext terrain 缓存并进入恢复检查",
          laserCloudTimeNs * 1e-9, lastStackedNs * 1e-9);
      }

      rollTerrainVoxels();
      stats.expired_removed = expireOutdatedMembers(laserCloudTimeNs, decayTimeNs);

      const bool duplicate_frame = lastStackedNs == laserCloudTimeNs;
      if (!duplicate_frame) {
        lastStackedNs = laserCloudTimeNs;
        stats.input_points = static_cast<uint32_t>(laserCloudCropMembers.size());
        stackCropMembersIntoVoxels();
      }

      std::vector<terrain_analysis::TerrainMember> terrainMembers;
      for (int indX = terrainVoxelHalfWidth - 10; indX <= terrainVoxelHalfWidth + 10; indX++) {
        for (int indY = terrainVoxelHalfWidth - 10; indY <= terrainVoxelHalfWidth + 10; indY++) {
          const std::vector<terrain_analysis::TerrainMember> & members =
            terrainVoxelMembers[terrainVoxelWidth * indX + indY];
          terrainMembers.insert(terrainMembers.end(), members.begin(), members.end());
        }
      }

      size_t cached_members = 0;
      for (const auto & members : terrainVoxelMembers) {
        cached_members += members.size();
      }
      cacheOverflow = cached_members > static_cast<size_t>(maxCachedMembers);
      if (cacheOverflow) {
        clearAllTerrainVoxels();
        terrainMembers.clear();
      }

      // Geometry samples are rebuilt from live members, never stored over them.
      // One spatial sample contributes one ground vote, irrespective of cache depth.
      const bool useLegacySupport = obstacleCloudMode == "legacy" && obstacleSupport.mode != "off";
      const auto rawMembers = useLegacySupport ? terrainMembers :
        std::vector<terrain_analysis::TerrainMember>{};
      // Filtered far-field ground uses the paired fine measurement, with
      // producer deadlines; coarse centroids are not independent ground votes.
      if (obstacleCloudMode == "filtered") {
        terrainMembers = fineFrame.available ? fineFrame.members :
          std::vector<terrain_analysis::TerrainMember>{};
        stats.input_points = terrainMembers.size();
      }
      terrainMembers = terrain_analysis::geometrySamples(terrainMembers, scanVoxelSize, decayTimeNs);
      accumulatePlanarStatistics(terrainMembers, decayTimeNs);
      estimateGroundElevation();
      if (checkTerrainConn) {
        checkTerrainConnectivity();
      }

      FrameOutput result = buildFarFieldOutput(terrainMembers, decayTimeNs, stats);
      std::string obstacleDiagnostic;
      bool obstacleFilterValid = true;
      auto refreshOutputStats = [&]() {
          stats.output_points = result.points.size();
          // Preserve the earlier ground/local deadline and tighten it with
          // the final supported far-field geometry.
          for (const auto & point : result.points) {
            stats.min_expiry_ns = terrain_analysis::earlierValidTime(
              stats.min_expiry_ns, point.source_time_ns);
            if (point.origin.measurement_ns > 0) {
              stats.oldest_source_ns = terrain_analysis::earlierValidTime(
                stats.oldest_source_ns, point.origin.measurement_ns);
            }
          }
        };
      if (useLegacySupport) {
        FrameStats rawStats;
        const auto rawOutput = buildFarFieldOutput(rawMembers, decayTimeNs, rawStats);
        auto supported = obstacleSupport.process(
          rawOutput.points, laserCloudTimeNs, inputValidity.source_frame_ns,
          vehicleX, vehicleY);
        result.points = std::move(supported.points);
        result.diag_points = rawOutput.points;
        result.ground_valid = result.ground_valid && rawOutput.ground_valid && supported.available;
        if (!supported.available) {result.ground_reason = supported.diagnostic;}
        refreshOutputStats();
        std_msgs::msg::Header header;
        header.frame_id = "odom";
        header.stamp = laserCloudStamp;
        pubCandidates->publish(terrain_analysis::supportDebugCloud(supported.decisions, header));
      }

      if (obstacleCloudMode != "legacy" && fineFrame.available) {
        FrameStats fineStats;
        const auto fineOutput = buildFarFieldOutput(fineFrame.members, decayTimeNs, fineStats);
        std::vector<terrain_analysis::OutputPoint> shadowPoints = fineOutput.points;
        if (obstacleCloudMode == "filtered") {
          result = fineOutput;
          stats = fineStats;
          stats.input_points = fineFrame.members.size();
        }
        if (obstacleCloudMode == "filtered" && !fineOutput.ground_valid && !maskUnknownGround) {
          obstacleFilterValid = false;
          obstacleDiagnostic = fineOutput.ground_reason;
        } else if (obstacleSupport.mode != "off") {
          auto supported = obstacleSupport.process(
            fineOutput.points, laserCloudTimeNs, fineFrame.source_frame_ns,
            vehicleX, vehicleY);
          shadowPoints = supported.points;
          std_msgs::msg::Header header;
          header.frame_id = "odom";
          header.stamp = laserCloudStamp;
          pubCandidates->publish(terrain_analysis::supportDebugCloud(supported.decisions, header));
          if (obstacleCloudMode == "filtered") {
            // A complete fine frame can legitimately contain no far-field
            // output. Near-field coverage is validated below before publishing.
            result.points = std::move(supported.points);
            result.diag_points = fineOutput.points;
            result.ground_valid = result.ground_valid && fineOutput.ground_valid &&
              supported.available;
            obstacleFilterValid = supported.available;
            if (!supported.available) {
              result.ground_reason = supported.diagnostic;
              obstacleDiagnostic = supported.diagnostic;
            }
            refreshOutputStats();
          } else if (!supported.available) {
            obstacleDiagnostic = supported.diagnostic;
          }
        }
        sensor_msgs::msg::PointCloud2 shadowCloud;
        terrain_analysis::buildOutputCloud(shadowPoints, "odom", laserCloudStamp, shadowCloud);
        pubObstacleShadow->publish(shadowCloud);
      } else if (obstacleCloudMode == "filtered") {
        obstacleFilterValid = false;
        result.ground_valid = false;
        result.ground_reason = fineFrame.diagnostic;
        obstacleDiagnostic = fineFrame.diagnostic;
        refreshOutputStats();
      } else if (obstacleCloudMode == "shadow" && !fineFrame.available) {
        obstacleDiagnostic = fineFrame.diagnostic;
      }

      if (!sourceValid) {
        result.ground_valid = false;
        result.ground_reason = "obstacle_source_unpaired_or_invalid";
      }
      if (cacheOverflow || (strictValidity && false)) {
        result.ground_valid = false;
        result.ground_reason = cacheOverflow ? "member_cache_overflow" : "ground_support_missing";
      }

      bool nearFieldValid = true;
      bool nearFieldEmptyObs = false;
      if (pauseReason.empty()) {
        nearFieldValid = mergeLocalNearField(
          std::max(laserCloudTimeNs, consume_now_ns), result, stats);
        if (!nearFieldValid) {
          // 借用聚合全部到期且 ext 无法从成员重算：等待新 local 结果，本帧不可用。
          pauseReason = "local_members_expired";
        }
        if (!localCloudHasPoints && local_status_ok) {
          // 有效地面下的真实空近场：保持可用，不能用新鲜空云伪装故障。
          nearFieldEmptyObs = true;
        }
      }

      clearingCloud = false;

      // 无条件硬暂停：local 新鲜度/字段缺失（2026-09-08 既有保护，显式拒绝旧格式）；
      // 借用聚合全部到期也不能把缺失近场发成空闲（A1.5 正确性，不分模式）。
      const bool hardPause = pauseReason == "local_terrain_stale" ||
        pauseReason == "local_members_expired";
      // A 严格门（strict_validity）：状态未配对、远场/local 地面失效时暂停正式输出；
      // shadow 模式继续发布但状态如实上报，供运维观察，不能静默退回只看帧戳。
      const bool farCoverageValid = result.ground_valid || (maskUnknownGround &&
        (result.ground_reason == "ground_support_missing" || result.ground_reason == "ground_chain_missing") &&
        sentry_interfaces::validUnknownBounds(result.unknown_bounds));
      if (local_status_ok && !localUnknownBounds.empty()) {
        result.unknown_bounds.insert(result.unknown_bounds.end(),
          localUnknownBounds.begin(), localUnknownBounds.end());
        stats.min_expiry_ns = terrain_analysis::earlierValidTime(
          stats.min_expiry_ns, localStatusValidUntilNs);
      }
      const bool partialOutput = maskUnknownGround && farCoverageValid && local_status_ok &&
        (!result.ground_valid || !localStatusGroundValid) && !result.points.empty() &&
        sentry_interfaces::validUnknownBounds(result.unknown_bounds) &&
        stats.min_expiry_ns > std::max(laserCloudTimeNs, consume_now_ns);
      const bool strictPause = strictValidity && !hardPause &&
        (pauseReason == "local_status_unpaired" ||
        ((!result.ground_valid || !localStatusGroundValid) && !partialOutput) || !local_status_ok);
      const bool publishOutput = sourceValid && obstacleFilterValid && !hardPause && !strictPause;
      if (hardPause || strictPause) {
        RCLCPP_WARN_THROTTLE(
          nh->get_logger(), *nh->get_clock(), 1000,
          "terrain_map_ext 暂停：远场地面 %s，近场 %s；本地过期成员 %u",
          result.ground_valid ? "有效" : result.ground_reason.c_str(), pauseReason.c_str(),
          stats.local_members_expired);
      }
      if (publishOutput) {
        sensor_msgs::msg::PointCloud2 terrainCloud2;
        terrain_analysis::buildOutputCloud(result.points, "odom", laserCloudStamp, terrainCloud2);
        pubTerrainCloud->publish(terrainCloud2);
      } else if (!result.diag_points.empty()) {
        sensor_msgs::msg::PointCloud2 diagCloud2;
        terrain_analysis::buildOutputCloud(
          result.diag_points, "odom", laserCloudStamp, diagCloud2);
        pubDiagCloud->publish(diagCloud2);
      }

      sentry_interfaces::msg::TerrainCloudStatus statusMsg;
      statusMsg.header.stamp = laserCloudStamp;
      statusMsg.header.frame_id = "odom";
      statusMsg.source = "terrain_analysis_ext";
      statusMsg.ground_valid = result.ground_valid && localStatusGroundValid && local_status_ok;
      const bool frame_reported_ok =
        pauseReason.empty() && (statusMsg.ground_valid || partialOutput) && nearFieldValid && local_status_ok;
      statusMsg.output_valid = publishOutput && frame_reported_ok;
      statusMsg.partial_output = statusMsg.output_valid && partialOutput;
      if (statusMsg.partial_output) {statusMsg.unknown_bounds = result.unknown_bounds;}
      statusMsg.degraded = rewindRecovery || duplicate_frame || !frame_reported_ok;
      statusMsg.input_points = stats.input_points;
      statusMsg.expired_members_removed = stats.expired_removed;
      statusMsg.output_points = publishOutput ? stats.output_points : 0u;
      statusMsg.unexplained_points = stats.unexplained_points;
      statusMsg.ground_cells_with_points = stats.ground_cells_with_points;
      statusMsg.ground_cells_valid = stats.ground_cells_valid;
      statusMsg.oldest_source = terrain_analysis::nsToStamp(
        stats.oldest_source_ns == terrain_analysis::kInvalidTimeNs ? laserCloudTimeNs
                                                                   : stats.oldest_source_ns);
      statusMsg.watermark = laserCloudStamp;
      statusMsg.valid_until = terrain_analysis::nsToStamp(
        stats.min_expiry_ns == terrain_analysis::kInvalidTimeNs ? laserCloudTimeNs
                                                                : stats.min_expiry_ns);
      statusMsg.reset_generation = resetGeneration;
      if (rewindRecovery) {
        statusMsg.diagnostic = "clock_rewind_recovery";
      } else if (!pauseReason.empty()) {
        statusMsg.diagnostic = pauseReason;
      } else if (!result.ground_valid) {
        statusMsg.diagnostic = result.ground_reason;
      } else if (!local_status_ok) {
        statusMsg.diagnostic = "local_ground_invalid";
      } else if (statusMsg.partial_output) {
        statusMsg.diagnostic = "ground_support_missing_masked";
      } else if (duplicate_frame) {
        statusMsg.diagnostic = "duplicate_frame";
      } else if (!obstacleDiagnostic.empty()) {
        statusMsg.diagnostic = "obstacle_" + obstacleDiagnostic;
      } else if (nearFieldEmptyObs) {
        statusMsg.diagnostic = "ok_near_field_empty";
      } else {
        statusMsg.diagnostic = "ok";
      }
      pubStatus->publish(statusMsg);

      sentry_interfaces::msg::SensorHealth health;
      health.header.stamp = laserCloudStamp;
      health.sensor_name = "terrain_analysis_ext";
      health.healthy = statusMsg.ground_valid && statusMsg.output_valid;
      health.degraded = !statusMsg.ground_valid;
      health.diagnostic = statusMsg.diagnostic;
      pubHealth->publish(health);

      const auto process_end = std::chrono::steady_clock::now();
      const double process_ms =
        std::chrono::duration<double, std::milli>(process_end - process_start).count();
      RCLCPP_INFO_THROTTLE(
        nh->get_logger(), *nh->get_clock(), 5000,
        "terrain_ext: in=%u exp=%u out=%u unexplained=%u local_expired=%u valid_for=%.3fs %s "
        "(%.1fms)",
        stats.input_points, stats.expired_removed, publishOutput ? stats.output_points : 0u,
        stats.unexplained_points, stats.local_members_expired,
        (stats.min_expiry_ns == terrain_analysis::kInvalidTimeNs ? laserCloudTimeNs
          : stats.min_expiry_ns - laserCloudTimeNs) * 1e-9,
        statusMsg.diagnostic.c_str(), process_ms);
    }

    if (rclcpp::ok()) {
      rate.sleep();
    }
  }

  subOdometry.reset();
  subLaserCloud.reset();
  subJoystick.reset();
  subClearing.reset();
  subTerrainCloudLocal.reset();
  subTerrainStatusLocal.reset();
  pubCandidates.reset();
  pubObstacleShadow.reset();
  pubTerrainCloud.reset();
  pubDiagCloud.reset();
  pubStatus.reset();
  pubHealth.reset();
  obstacleCloudInput.reset();
  inputValidity.reset();
  obstacleSupport.reset();
  terrainClock.reset();
  nh.reset();
  if (rclcpp::ok()) {
    rclcpp::shutdown();
  }
  return 0;
}
