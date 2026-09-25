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
// 2026-09-14 起为本仓 fork（基线见 UPSTREAM_BASELINE.json）。
//
// A 批修改（task-2026-09-14-near-cloud-software.md §3 A1）：
// - 每帧先删过期成员再做地面估计与发布，过期不再等待 100 点 / voxelTimeUpdateThre。
// - 成员层与聚合层分离：聚合来源时间取成员最早值，到期整体失效，不伪造单点身份。
// - 地面基准有效性：所需区域内候选点的支持数 / 有限性不足时报告不可用；
//   严格模式（strict_validity）下暂停正式输出，只发诊断话题。
// - 输出点云附带 t_sec/t_nsec = 该证据的有效期截止时刻（注册来源 + decayTime）。
// - terrain_map_status 按同一处理帧配对发布状态；terrain_health 兼容运维视图。

#include <math.h>
#include <chrono>
#include <csignal>
#include <cmath>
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

double scanVoxelSize = 0.05;
double decayTime = 2.0;
double noDecayDis = 4.0;
double clearingDis = 8.0;
bool clearingCloud = false;
bool useSorting = true;
double quantileZ = 0.25;
bool considerDrop = false;
bool limitGroundLift = false;
double maxGroundLift = 0.15;
bool clearDyObs = false;
double minDyObsDis = 0.3;
double minDyObsAngle = 0;
double minDyObsRelZ = -0.5;
double absDyObsRelZThre = 0.2;
double minDyObsVFOV = -16.0;
double maxDyObsVFOV = 16.0;
int minDyObsPointNum = 1;
bool noDataObstacle = false;
int noDataBlockSkipNum = 0;
int minBlockPointNum = 10;
double vehicleHeight = 1.5;
int voxelPointUpdateThre = 100;
double voxelTimeUpdateThre = 2.0;
double minRelZ = -1.5;
double maxRelZ = 0.2;
double disRatioZ = 0.2;
// A 批新增参数。
bool strictValidity = false;
bool maskUnknownGround = false;
terrain_analysis::InputValidity inputValidity;
terrain_analysis::ObstacleSupport obstacleSupport;
terrain_analysis::ObstacleCloudInput obstacleCloudInput;
std::string obstacleCloudMode = "legacy";
bool sourceValid = true;
double groundReferenceZ = 0.0;
double groundSupportBand = 0.04;
int maxCachedMembers = 500000;
bool cacheOverflow = false;
double groundRequiredRadius = 5.0;

// terrain voxel parameters
float terrainVoxelSize = 1.0;
int terrainVoxelShiftX = 0;
int terrainVoxelShiftY = 0;
const int terrainVoxelWidth = 21;
int terrainVoxelHalfWidth = (terrainVoxelWidth - 1) / 2;
constexpr int kTerrainVoxelNum = terrainVoxelWidth * terrainVoxelWidth;

// planar voxel parameters
float planarVoxelSize = 0.2;
const int planarVoxelWidth = 51;
int planarVoxelHalfWidth = (planarVoxelWidth - 1) / 2;
constexpr int kPlanarVoxelNum = planarVoxelWidth * planarVoxelWidth;

// A 批：成员层缓存。聚合结果也存这里（来源时间取成员最早值），
// 到期在每帧开头统一删除；不再用 PCL VoxelGrid 平均时间字段。
std::vector<terrain_analysis::TerrainMember> terrainVoxelMembers[kTerrainVoxelNum];
bool terrainVoxelCollapsedOnce[kTerrainVoxelNum] = {false};
int64_t terrainVoxelLastCollapseNs[kTerrainVoxelNum] = {0};
int terrainVoxelUpdateNum[kTerrainVoxelNum] = {0};

float planarVoxelElev[kPlanarVoxelNum] = {0};
int planarVoxelEdge[kPlanarVoxelNum] = {0};
int planarVoxelDyObs[kPlanarVoxelNum] = {0};
// A 批：每个平面格的最早样本来源时间（含 3x3 邻域扩散样本），用于地面基准有效期。
int64_t planarMinSampleNs[kPlanarVoxelNum] = {0};
int64_t planarMinExpiryNs[kPlanarVoxelNum] = {0};
std::vector<float> planarPointElev[kPlanarVoxelNum];

int64_t laserCloudTimeNs = terrain_analysis::kInvalidTimeNs;
builtin_interfaces::msg::Time laserCloudStamp;
int64_t lastStackedNs = terrain_analysis::kInvalidTimeNs;
bool newlaserCloud = false;
uint32_t resetGeneration = 0;
bool rewindRecovery = false;
std::chrono::steady_clock::time_point obstacleWaitStart;

std::vector<terrain_analysis::TerrainMember> laserCloudCropMembers;

float vehicleRoll = 0, vehiclePitch = 0, vehicleYaw = 0;
float vehicleX = 0, vehicleY = 0, vehicleZ = 0;

float sinVehicleRoll = 0, cosVehicleRoll = 0;
float sinVehiclePitch = 0, cosVehiclePitch = 0;
float sinVehicleYaw = 0, cosVehicleYaw = 0;

// 统计（每帧处理水位用）。
struct FrameStats
{
  uint32_t input_points = 0;
  uint32_t expired_removed = 0;
  uint32_t output_points = 0;
  uint32_t unexplained_points = 0;
  uint32_t ground_cells_with_points = 0;
  uint32_t ground_cells_valid = 0;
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

  sinVehicleRoll = sin(vehicleRoll);
  cosVehicleRoll = cos(vehicleRoll);
  sinVehiclePitch = sin(vehiclePitch);
  cosVehiclePitch = cos(vehiclePitch);
  sinVehicleYaw = sin(vehicleYaw);
  cosVehicleYaw = cos(vehicleYaw);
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
    if (
      point.z - vehicleZ > minRelZ - disRatioZ * dis &&
      point.z - vehicleZ < maxRelZ + disRatioZ * dis &&
      dis < terrainVoxelSize * (terrainVoxelHalfWidth + 1)) {
      laserCloudCropMembers.push_back(point);
    }
  }

  newlaserCloud = true;
  obstacleWaitStart = std::chrono::steady_clock::now();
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

// A1.2：每帧先删过期成员（不等待 100 点 / voxelTimeUpdateThre 触发）。
// noDecayDis 内成员沿用旧豁免；严格模式已在启动时拒绝该配置。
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

// 平面格统计：z 窗口样本的 3x3 扩散 + 动态障碍角门（与上游实现一致）。
static void accumulatePlanarStatistics(
  const std::vector<terrain_analysis::TerrainMember> & terrainMembers, int64_t decay_ns)
{
  const size_t terrainCloudSize = terrainMembers.size();

  for (int i = 0; i < kPlanarVoxelNum; i++) {
    planarVoxelElev[i] = 0;
    planarVoxelEdge[i] = 0;
    planarVoxelDyObs[i] = 0;
    planarPointElev[i].clear();
    planarMinSampleNs[i] = terrain_analysis::kInvalidTimeNs;
    planarMinExpiryNs[i] = terrain_analysis::kInvalidTimeNs;
  }

  for (size_t i = 0; i < terrainCloudSize; i++) {
    const terrain_analysis::TerrainMember & point = terrainMembers[i];

    int indX = static_cast<int>((point.x - vehicleX + planarVoxelSize / 2) / planarVoxelSize) +
               planarVoxelHalfWidth;
    int indY = static_cast<int>((point.y - vehicleY + planarVoxelSize / 2) / planarVoxelSize) +
               planarVoxelHalfWidth;

    if (point.x - vehicleX + planarVoxelSize / 2 < 0) indX--;
    if (point.y - vehicleY + planarVoxelSize / 2 < 0) indY--;

    if (point.z - vehicleZ > minRelZ && point.z - vehicleZ < maxRelZ &&
      (!strictValidity || std::abs(point.z - groundReferenceZ) <= groundSupportBand)) {
      for (int dX = -1; dX <= 1; dX++) {
        for (int dY = -1; dY <= 1; dY++) {
          if (
            indX + dX >= 0 && indX + dX < planarVoxelWidth && indY + dY >= 0 &&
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

    // Filtered input contains only the complete current fine frame. The
    // historical-cache clearing heuristic must not require a coarse centroid
    // to vouch for those current measurements.
    if (clearDyObs && obstacleCloudMode != "filtered") {
      if (indX >= 0 && indX < planarVoxelWidth && indY >= 0 && indY < planarVoxelWidth) {
        float pointX1 = point.x - vehicleX;
        float pointY1 = point.y - vehicleY;
        float pointZ1 = point.z - vehicleZ;

        float dis1 = sqrt(pointX1 * pointX1 + pointY1 * pointY1);
        if (dis1 > minDyObsDis) {
          float angle1 = atan2(pointZ1 - minDyObsRelZ, dis1) * 180.0 / M_PI;
          if (angle1 > minDyObsAngle) {
            float pointX2 = pointX1 * cosVehicleYaw + pointY1 * sinVehicleYaw;
            float pointY2 = -pointX1 * sinVehicleYaw + pointY1 * cosVehicleYaw;
            float pointZ2 = pointZ1;

            float pointX3 = pointX2 * cosVehiclePitch - pointZ2 * sinVehiclePitch;
            float pointY3 = pointY2;
            float pointZ3 = pointX2 * sinVehiclePitch + pointZ2 * cosVehiclePitch;

            float pointX4 = pointX3;
            float pointY4 = pointY3 * cosVehicleRoll + pointZ3 * sinVehicleRoll;
            float pointZ4 = -pointY3 * sinVehicleRoll + pointZ3 * cosVehicleRoll;

            float dis4 = sqrt(pointX4 * pointX4 + pointY4 * pointY4);
            float angle4 = atan2(pointZ4, dis4) * 180.0 / M_PI;
            if (
              (angle4 > minDyObsVFOV && angle4 < maxDyObsVFOV) ||
              fabs(pointZ4) < absDyObsRelZThre) {
              planarVoxelDyObs[planarVoxelWidth * indX + indY]++;
            }
          }
        } else {
          planarVoxelDyObs[planarVoxelWidth * indX + indY] += minDyObsPointNum;
        }
      }
    }
  }

  if (clearDyObs && obstacleCloudMode != "filtered") {
    for (size_t i = 0; i < laserCloudCropMembers.size(); i++) {
      const terrain_analysis::TerrainMember & point = laserCloudCropMembers[i];

      int indX =
        static_cast<int>((point.x - vehicleX + planarVoxelSize / 2) / planarVoxelSize) +
        planarVoxelHalfWidth;
      int indY =
        static_cast<int>((point.y - vehicleY + planarVoxelSize / 2) / planarVoxelSize) +
        planarVoxelHalfWidth;

      if (point.x - vehicleX + planarVoxelSize / 2 < 0) indX--;
      if (point.y - vehicleY + planarVoxelSize / 2 < 0) indY--;

      if (indX >= 0 && indX < planarVoxelWidth && indY >= 0 && indY < planarVoxelWidth) {
        float pointX1 = point.x - vehicleX;
        float pointY1 = point.y - vehicleY;
        float pointZ1 = point.z - vehicleZ;

        float dis1 = sqrt(pointX1 * pointX1 + pointY1 * pointY1);
        float angle1 = atan2(pointZ1 - minDyObsRelZ, dis1) * 180.0 / M_PI;
        if (angle1 > minDyObsAngle) {
          planarVoxelDyObs[planarVoxelWidth * indX + indY] = 0;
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

        if (
          planarPointElev[i][quantileID] > planarPointElev[i][0] + maxGroundLift &&
          limitGroundLift) {
          planarVoxelElev[i] = planarPointElev[i][0] + maxGroundLift;
        } else {
          planarVoxelElev[i] = planarPointElev[i][quantileID];
        }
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

// A1.7/A1.8/A1.9：输出构造与地面基准有效性判定。
// 参与判定的格 = 所需半径内含 z 窗口候选点的格；区域外未观测格不令全车失效。
// 所需区域内无法给出有效地面基准的候选点计为 unexplained，不进入正式输出；
// 严格模式据此暂停正式输出（不能静默删点后照发 healthy，也不发新鲜空云）。
static FrameOutput buildFrameOutput(
  const std::vector<terrain_analysis::TerrainMember> & terrainMembers, int64_t decay_ns,
  FrameStats & stats)
{
  FrameOutput result;
  std::set<int> unknownCells;
  std::vector<int> candidateCells;
  {
    std::vector<bool> cellSeen(kPlanarVoxelNum, false);
    for (size_t i = 0; i < terrainMembers.size(); i++) {
      const terrain_analysis::TerrainMember & point = terrainMembers[i];
      if (!(point.z - vehicleZ > minRelZ && point.z - vehicleZ < maxRelZ)) {
        continue;
      }
      const float dis = sqrt(
        (point.x - vehicleX) * (point.x - vehicleX) +
        (point.y - vehicleY) * (point.y - vehicleY));
      if (dis > groundRequiredRadius) {
        continue;
      }
      int indX =
        static_cast<int>((point.x - vehicleX + planarVoxelSize / 2) / planarVoxelSize) +
        planarVoxelHalfWidth;
      int indY =
        static_cast<int>((point.y - vehicleY + planarVoxelSize / 2) / planarVoxelSize) +
        planarVoxelHalfWidth;
      if (point.x - vehicleX + planarVoxelSize / 2 < 0) indX--;
      if (point.y - vehicleY + planarVoxelSize / 2 < 0) indY--;
      if (indX < 0 || indX >= planarVoxelWidth || indY < 0 || indY >= planarVoxelWidth) {
        continue;
      }
      const int ind = planarVoxelWidth * indX + indY;
      if (!cellSeen[ind]) {
        cellSeen[ind] = true;
        candidateCells.push_back(ind);
      }
    }
  }

  for (int ind : candidateCells) {
    stats.ground_cells_with_points++;
    const int support = static_cast<int>(planarPointElev[ind].size());
    const bool cellValid =
      terrain_analysis::groundEstimateValid(support, minBlockPointNum, planarVoxelElev[ind]);
    if (cellValid) {
      stats.ground_cells_valid++;
      if (planarMinSampleNs[ind] != terrain_analysis::kInvalidTimeNs) {
        const int64_t cellExpiry = planarMinExpiryNs[ind];
        if (stats.min_expiry_ns == terrain_analysis::kInvalidTimeNs ||
          cellExpiry < stats.min_expiry_ns) {
          stats.min_expiry_ns = cellExpiry;
        }
        if (stats.oldest_source_ns == terrain_analysis::kInvalidTimeNs ||
          planarMinSampleNs[ind] < stats.oldest_source_ns) {
          stats.oldest_source_ns = planarMinSampleNs[ind];
        }
      }
    }
  }

  for (size_t i = 0; i < terrainMembers.size(); i++) {
    const terrain_analysis::TerrainMember & point = terrainMembers[i];
    if (!(point.z - vehicleZ > minRelZ && point.z - vehicleZ < maxRelZ)) {
      continue;
    }
    int indX =
      static_cast<int>((point.x - vehicleX + planarVoxelSize / 2) / planarVoxelSize) +
      planarVoxelHalfWidth;
    int indY =
      static_cast<int>((point.y - vehicleY + planarVoxelSize / 2) / planarVoxelSize) +
      planarVoxelHalfWidth;
    if (point.x - vehicleX + planarVoxelSize / 2 < 0) indX--;
    if (point.y - vehicleY + planarVoxelSize / 2 < 0) indY--;
    if (indX < 0 || indX >= planarVoxelWidth || indY < 0 || indY >= planarVoxelWidth) {
      continue;
    }
    const int ind = planarVoxelWidth * indX + indY;
    const float dis = sqrt(
      (point.x - vehicleX) * (point.x - vehicleX) +
      (point.y - vehicleY) * (point.y - vehicleY));
    const bool inRequiredRegion = dis <= groundRequiredRadius;
    const bool cellValid = terrain_analysis::groundEstimateValid(
      static_cast<int>(planarPointElev[ind].size()), minBlockPointNum, planarVoxelElev[ind]);

    if (inRequiredRegion && !cellValid) {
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
        result.ground_reason = "ground_support_missing";
      }
      // 保守：无法解释的点不进入正式输出；诊断话题保留用于观察。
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

    if (planarVoxelDyObs[ind] < minDyObsPointNum || !clearDyObs || obstacleCloudMode == "filtered") {
      float disZ = point.z - planarVoxelElev[ind];
      if (considerDrop) disZ = fabs(disZ);
      int planarPointElevSize = planarPointElev[ind].size();
      if (disZ >= 0 && disZ < vehicleHeight && planarPointElevSize >= minBlockPointNum) {
        terrain_analysis::OutputPoint out;
        out.origin = point.origin;
        out.x = point.x;
        out.y = point.y;
        out.z = point.z;
        out.intensity = disZ;
        // 输出截止不得晚于几何成员与地面基准任一到期时刻。
        int64_t expiry = terrain_analysis::memberExpiry(point, decay_ns);
        if (planarMinSampleNs[ind] != terrain_analysis::kInvalidTimeNs) {
          const int64_t groundExpiry = planarMinExpiryNs[ind];
          if (groundExpiry < expiry) expiry = groundExpiry;
        }
        out.source_time_ns = expiry;
        result.points.push_back(out);
        result.diag_points.push_back(out);
        stats.output_points++;
        if (point.source_time_ns != terrain_analysis::kInvalidTimeNs) {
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
    }
  }

  return result;
}

// 无数据障碍是显式声明的合成证据，不属于 A 严格契约；仅在非严格模式保留。
static void appendNoDataObstacles(
  int64_t watermark_ns, int64_t decay_ns, FrameOutput & result, FrameStats & stats)
{
  for (int i = 0; i < kPlanarVoxelNum; i++) {
    int planarPointElevSize = planarPointElev[i].size();
    if (planarPointElevSize < minBlockPointNum) {
      planarVoxelEdge[i] = 1;
    }
  }

  for (int noDataBlockSkipCount = 0; noDataBlockSkipCount < noDataBlockSkipNum;
    noDataBlockSkipCount++) {
    for (int i = 0; i < kPlanarVoxelNum; i++) {
      if (planarVoxelEdge[i] >= 1) {
        int indX = static_cast<int>(i / planarVoxelWidth);
        int indY = i % planarVoxelWidth;
        bool edgeVoxel = false;
        for (int dX = -1; dX <= 1; dX++) {
          for (int dY = -1; dY <= 1; dY++) {
            if (
              indX + dX >= 0 && indX + dX < planarVoxelWidth && indY + dY >= 0 &&
              indY + dY < planarVoxelWidth) {
              if (
                planarVoxelEdge[planarVoxelWidth * (indX + dX) + indY + dY] <
                planarVoxelEdge[i]) {
                edgeVoxel = true;
              }
            }
          }
        }

        if (!edgeVoxel) planarVoxelEdge[i]++;
      }
    }
  }

  for (int i = 0; i < kPlanarVoxelNum; i++) {
    if (planarVoxelEdge[i] > noDataBlockSkipNum) {
      int indX = static_cast<int>(i / planarVoxelWidth);
      int indY = i % planarVoxelWidth;

      terrain_analysis::OutputPoint out;
      out.x = planarVoxelSize * (indX - planarVoxelHalfWidth) + vehicleX;
      out.y = planarVoxelSize * (indY - planarVoxelHalfWidth) + vehicleY;
      out.z = vehicleZ;
      out.intensity = vehicleHeight;
      out.source_time_ns = watermark_ns + decay_ns;

      out.x -= planarVoxelSize / 4.0f;
      out.y -= planarVoxelSize / 4.0f;
      result.points.push_back(out);
      result.diag_points.push_back(out);

      out.x += planarVoxelSize / 2.0f;
      result.points.push_back(out);
      result.diag_points.push_back(out);

      out.y += planarVoxelSize / 2.0f;
      result.points.push_back(out);
      result.diag_points.push_back(out);

      out.x -= planarVoxelSize / 2.0f;
      result.points.push_back(out);
      result.diag_points.push_back(out);
      stats.output_points += 4;
    }
  }
}

int main(int argc, char ** argv)
{
  rclcpp::init(
    argc, argv, rclcpp::InitOptions(), rclcpp::SignalHandlerOptions::None);
  std::signal(SIGINT, requestShutdown);
  std::signal(SIGTERM, requestShutdown);
  auto nh = rclcpp::Node::make_shared("terrainAnalysis");
  inputValidity.configure(nh);

  nh->declare_parameter<double>("scanVoxelSize", scanVoxelSize);
  nh->declare_parameter<double>("decayTime", decayTime);
  nh->declare_parameter<double>("noDecayDis", noDecayDis);
  nh->declare_parameter<double>("clearingDis", clearingDis);
  nh->declare_parameter<bool>("useSorting", useSorting);
  nh->declare_parameter<double>("quantileZ", quantileZ);
  nh->declare_parameter<bool>("considerDrop", considerDrop);
  nh->declare_parameter<bool>("limitGroundLift", limitGroundLift);
  nh->declare_parameter<double>("maxGroundLift", maxGroundLift);
  nh->declare_parameter<bool>("clearDyObs", clearDyObs);
  nh->declare_parameter<double>("minDyObsDis", minDyObsDis);
  nh->declare_parameter<double>("minDyObsAngle", minDyObsAngle);
  nh->declare_parameter<double>("minDyObsRelZ", minDyObsRelZ);
  nh->declare_parameter<double>("absDyObsRelZThre", absDyObsRelZThre);
  nh->declare_parameter<double>("minDyObsVFOV", minDyObsVFOV);
  nh->declare_parameter<double>("maxDyObsVFOV", maxDyObsVFOV);
  nh->declare_parameter<int>("minDyObsPointNum", minDyObsPointNum);
  nh->declare_parameter<bool>("noDataObstacle", noDataObstacle);
  nh->declare_parameter<int>("noDataBlockSkipNum", noDataBlockSkipNum);
  nh->declare_parameter<int>("minBlockPointNum", minBlockPointNum);
  nh->declare_parameter<double>("vehicleHeight", vehicleHeight);
  nh->declare_parameter<int>("voxelPointUpdateThre", voxelPointUpdateThre);
  nh->declare_parameter<double>("voxelTimeUpdateThre", voxelTimeUpdateThre);
  nh->declare_parameter<double>("minRelZ", minRelZ);
  nh->declare_parameter<double>("maxRelZ", maxRelZ);
  nh->declare_parameter<double>("disRatioZ", disRatioZ);
  nh->declare_parameter<bool>("strict_validity", strictValidity);
  nh->declare_parameter<double>("ground_required_radius", groundRequiredRadius);
  nh->declare_parameter<double>("ground_reference_z", groundReferenceZ);
  nh->declare_parameter<double>("ground_support_band", groundSupportBand);
  nh->declare_parameter<int>("max_cached_members", maxCachedMembers);

  nh->get_parameter("scanVoxelSize", scanVoxelSize);
  nh->get_parameter("decayTime", decayTime);
  nh->get_parameter("noDecayDis", noDecayDis);
  nh->get_parameter("clearingDis", clearingDis);
  nh->get_parameter("useSorting", useSorting);
  nh->get_parameter("quantileZ", quantileZ);
  nh->get_parameter("considerDrop", considerDrop);
  nh->get_parameter("limitGroundLift", limitGroundLift);
  nh->get_parameter("maxGroundLift", maxGroundLift);
  nh->get_parameter("clearDyObs", clearDyObs);
  nh->get_parameter("minDyObsDis", minDyObsDis);
  nh->get_parameter("minDyObsAngle", minDyObsAngle);
  nh->get_parameter("minDyObsRelZ", minDyObsRelZ);
  nh->get_parameter("absDyObsRelZThre", absDyObsRelZThre);
  nh->get_parameter("minDyObsVFOV", minDyObsVFOV);
  nh->get_parameter("maxDyObsVFOV", maxDyObsVFOV);
  nh->get_parameter("minDyObsPointNum", minDyObsPointNum);
  nh->get_parameter("noDataObstacle", noDataObstacle);
  nh->get_parameter("noDataBlockSkipNum", noDataBlockSkipNum);
  nh->get_parameter("minBlockPointNum", minBlockPointNum);
  nh->get_parameter("vehicleHeight", vehicleHeight);
  nh->get_parameter("voxelPointUpdateThre", voxelPointUpdateThre);
  nh->get_parameter("voxelTimeUpdateThre", voxelTimeUpdateThre);
  nh->get_parameter("minRelZ", minRelZ);
  nh->get_parameter("maxRelZ", maxRelZ);
  nh->get_parameter("disRatioZ", disRatioZ);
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

  if (!std::isfinite(decayTime) || decayTime <= 0.0) {
    RCLCPP_FATAL(nh->get_logger(), "decayTime 必须是有限正数");
    return 1;
  }
  if (!std::isfinite(groundRequiredRadius) || groundRequiredRadius <= 0.0) {
    RCLCPP_FATAL(nh->get_logger(), "ground_required_radius 必须是有限正数");
    return 1;
  }
  if (strictValidity) {
    // 计划 §3 A3.5：严格模式要求 noDecayDis=0；独立豁免策略不计严格过期通过。
    if (!std::isfinite(noDecayDis) || noDecayDis > 0.0) {
      RCLCPP_FATAL(nh->get_logger(), "strict_validity=true 要求 noDecayDis=0");
      return 1;
    }
    if (noDataObstacle) {
      RCLCPP_FATAL(nh->get_logger(), "strict_validity=true 不允许 noDataObstacle 伪造无数据障碍");
      return 1;
    }
  }

  obstacleCloudMode = nh->declare_parameter<std::string>("obstacle_cloud_mode", "legacy");
  if (obstacleCloudMode != "legacy" && obstacleCloudMode != "shadow" &&
    obstacleCloudMode != "filtered") {
    throw std::invalid_argument("obstacle_cloud_mode must be legacy/shadow/filtered");
  }
  maskUnknownGround = nh->declare_parameter<bool>("mask_unknown_ground", false);
  if (maskUnknownGround && (!strictValidity || obstacleCloudMode != "filtered")) {
    throw std::invalid_argument("mask_unknown_ground requires strict filtered input");
  }
  obstacleCloudInput.configure(nh, obstacleCloudMode != "legacy");
  obstacleSupport.configure(
    nh, scanVoxelSize, inputValidity.measurement, obstacleCloudMode != "legacy");
  if (obstacleCloudMode == "filtered" && obstacleSupport.mode == "off") {
    throw std::invalid_argument(
      "obstacle_cloud_mode=filtered requires obstacle_support_mode != off");
  }
  auto pubCandidates = nh->create_publisher<sensor_msgs::msg::PointCloud2>("terrain_candidates", 5);
  auto pubObstacleShadow = nh->create_publisher<sensor_msgs::msg::PointCloud2>(
    "terrain_obstacles_shadow", 5);
  const int64_t decayTimeNs = static_cast<int64_t>(decayTime * 1e9);

  auto subOdometry =
    nh->create_subscription<nav_msgs::msg::Odometry>("lidar_odometry", 5, odometryHandler);

  auto subLaserCloud =
    nh->create_subscription<sensor_msgs::msg::PointCloud2>("registered_scan", 5, laserCloudHandler);

  auto subJoystick = nh->create_subscription<sensor_msgs::msg::Joy>("joy", 5, joystickHandler);

  auto subClearing =
    nh->create_subscription<std_msgs::msg::Float32>("map_clearing", 5, clearingHandler);

  auto pubLaserCloud = nh->create_publisher<sensor_msgs::msg::PointCloud2>("terrain_map", 2);
  auto pubDiagCloud = nh->create_publisher<sensor_msgs::msg::PointCloud2>("terrain_map_diag", 2);
  auto pubStatus =
    nh->create_publisher<sentry_interfaces::msg::TerrainCloudStatus>("terrain_map_status", 5);
  auto pubHealth =
    nh->create_publisher<sentry_interfaces::msg::SensorHealth>("terrain_map_health", 5);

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
      newlaserCloud = false;
      const auto process_start = std::chrono::steady_clock::now();
      terrain_analysis::ObstacleCloudFrame fineFrame;
      if (obstacleCloudMode != "legacy") {
        fineFrame = obstacleCloudInput.take(laserCloudTimeNs);
      }
      FrameStats stats;
      rewindRecovery = false;

      // 时间回退：旧缓存引用未来时间会永不过期，必须整体清除并升代次。
      if (lastStackedNs != terrain_analysis::kInvalidTimeNs &&
        laserCloudTimeNs < lastStackedNs) {
        clearAllTerrainVoxels();
        resetGeneration++;
        rewindRecovery = true;
        RCLCPP_WARN(
          nh->get_logger(),
          "registered_scan 时间回退（%.3f s < %.3f s）：清除 terrain 缓存并进入恢复检查",
          laserCloudTimeNs * 1e-9, lastStackedNs * 1e-9);
      }

      rollTerrainVoxels();
      stats.expired_removed = expireOutdatedMembers(laserCloudTimeNs, decayTimeNs);

      // A1.4：重复戳不重复计数/刷新寿命；断流不伪造新测量戳。
      const bool duplicate_frame = lastStackedNs == laserCloudTimeNs;
      if (!duplicate_frame) {
        lastStackedNs = laserCloudTimeNs;
        stats.input_points = static_cast<uint32_t>(laserCloudCropMembers.size());
        stackCropMembersIntoVoxels();
      }

      // 收集中心区域成员。
      std::vector<terrain_analysis::TerrainMember> terrainMembers;
      for (int indX = terrainVoxelHalfWidth - 5; indX <= terrainVoxelHalfWidth + 5; indX++) {
        for (int indY = terrainVoxelHalfWidth - 5; indY <= terrainVoxelHalfWidth + 5; indY++) {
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
      // Filtered geometry and its ground must share the same complete fine
      // measurement. A 0.5 m primary centroid cannot supply 10 independent
      // 5 cm ground samples. No historical coarse points backfill this branch.
      if (obstacleCloudMode == "filtered") {
        terrainMembers = fineFrame.available ? fineFrame.members :
          std::vector<terrain_analysis::TerrainMember>{};
        stats.input_points = terrainMembers.size();
      }
      terrainMembers = terrain_analysis::geometrySamples(terrainMembers, scanVoxelSize, decayTimeNs);
      accumulatePlanarStatistics(terrainMembers, decayTimeNs);
      estimateGroundElevation();

      FrameOutput result = buildFrameOutput(terrainMembers, decayTimeNs, stats);
      std::string obstacleDiagnostic;
      auto refreshOutputStats = [&]() {
          stats.output_points = result.points.size();
          // Keep the ground deadline, then tighten it with the final
          // supported geometry. kInvalidTimeNs is a sentinel minimum,
          // not a value that can participate in an ordinary '<' comparison.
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
        const auto rawOutput = buildFrameOutput(rawMembers, decayTimeNs, rawStats);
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
        const auto fineOutput = buildFrameOutput(fineFrame.members, decayTimeNs, fineStats);
        std::vector<terrain_analysis::OutputPoint> shadowPoints = fineOutput.points;
        if (obstacleCloudMode == "filtered") {
          result = fineOutput;
          stats = fineStats;
          stats.input_points = fineFrame.members.size();
        }
        if (obstacleCloudMode == "filtered" && !fineOutput.ground_valid && !maskUnknownGround) {
          obstacleDiagnostic = fineOutput.ground_reason;
        } else if (obstacleCloudMode == "filtered" && fineOutput.points.empty()) {
          result.ground_valid = false;
          result.ground_reason = "obstacle_fine_output_empty";
          obstacleDiagnostic = result.ground_reason;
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
            if (supported.points.empty()) {
              supported.available = false;
              supported.diagnostic = "obstacle_output_empty";
            }
            result.points = std::move(supported.points);
            result.diag_points = fineOutput.points;
            result.ground_valid = result.ground_valid && fineOutput.ground_valid &&
              supported.available;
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
      if (cacheOverflow || (strictValidity && terrainMembers.empty() &&
        (obstacleCloudMode != "filtered" || fineFrame.available))) {
        result.ground_valid = false;
        result.ground_reason = cacheOverflow ? "member_cache_overflow" : "ground_support_missing";
      }
      if (noDataObstacle && !strictValidity) {
        appendNoDataObstacles(laserCloudTimeNs, decayTimeNs, result, stats);
      }

      clearingCloud = false;

      // A1.9：地面不可用帧只进诊断话题，不以正式新鲜空云推进 costmap / 建图。
      const bool partialOutput = maskUnknownGround && !result.ground_valid &&
        result.ground_reason == "ground_support_missing" && !result.points.empty() &&
        sentry_interfaces::validUnknownBounds(result.unknown_bounds) &&
        stats.min_expiry_ns > std::max(laserCloudTimeNs, nh->now().nanoseconds());
      const bool publishOutput = sourceValid &&
        (result.ground_valid || partialOutput || (!strictValidity && obstacleCloudMode != "filtered"));
      if (publishOutput) {
        sensor_msgs::msg::PointCloud2 terrainCloud2;
        terrain_analysis::buildOutputCloud(
          result.points, "odom", laserCloudStamp, terrainCloud2);
        pubLaserCloud->publish(terrainCloud2);
      } else if (!result.diag_points.empty()) {
        sensor_msgs::msg::PointCloud2 diagCloud2;
        terrain_analysis::buildOutputCloud(
          result.diag_points, "odom", laserCloudStamp, diagCloud2);
        pubDiagCloud->publish(diagCloud2);
      }

      // 状态与数据按同一处理帧配对发布。
      sentry_interfaces::msg::TerrainCloudStatus statusMsg;
      statusMsg.header.stamp = laserCloudStamp;
      statusMsg.header.frame_id = "odom";
      statusMsg.source = "terrain_analysis";
      statusMsg.ground_valid = result.ground_valid;
      statusMsg.partial_output = publishOutput && partialOutput;
      if (statusMsg.partial_output) {statusMsg.unknown_bounds = result.unknown_bounds;}
      statusMsg.output_valid = publishOutput;
      statusMsg.degraded = rewindRecovery || duplicate_frame;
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
      } else if (!result.ground_valid) {
        statusMsg.diagnostic = result.ground_reason;
      } else if (duplicate_frame) {
        statusMsg.diagnostic = "duplicate_frame";
      } else if (!obstacleDiagnostic.empty()) {
        statusMsg.diagnostic = "obstacle_" + obstacleDiagnostic;
      } else {
        statusMsg.diagnostic = "ok";
      }
      pubStatus->publish(statusMsg);

      sentry_interfaces::msg::SensorHealth health;
      health.header.stamp = laserCloudStamp;
      health.sensor_name = "terrain_analysis";
      health.healthy = result.ground_valid && publishOutput;
      health.degraded = !result.ground_valid;
      health.diagnostic = statusMsg.diagnostic;
      pubHealth->publish(health);

      const auto process_end = std::chrono::steady_clock::now();
      const double process_ms =
        std::chrono::duration<double, std::milli>(process_end - process_start).count();
      RCLCPP_INFO_THROTTLE(
        nh->get_logger(), *nh->get_clock(), 5000,
        "terrain: in=%u exp=%u out=%u unexplained=%u cells=%u valid_cells=%u oldest=%.3fs "
        "valid_for=%.3fs %s (%.1fms)",
        stats.input_points, stats.expired_removed,
        publishOutput ? stats.output_points : 0u, stats.unexplained_points,
        stats.ground_cells_with_points, stats.ground_cells_valid,
        (laserCloudTimeNs - (stats.oldest_source_ns == terrain_analysis::kInvalidTimeNs
          ? laserCloudTimeNs : stats.oldest_source_ns)) * 1e-9,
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
  pubCandidates.reset();
  pubObstacleShadow.reset();
  pubLaserCloud.reset();
  pubDiagCloud.reset();
  pubStatus.reset();
  pubHealth.reset();
  obstacleCloudInput.reset();
  inputValidity.reset();
  obstacleSupport.reset();
  nh.reset();
  if (rclcpp::ok()) {
    rclcpp::shutdown();
  }
  return 0;
}
