# Sisyphus Nav 参数调优指南

本指南面向部署和调试 sisyphus_nav 导航系统的工程师，涵盖从首次部署到现场调优的完整流程。

> **适用范围（2026-10-01 补注）**：本指南成文于 scan/AMCL 阶段。当前实车入口是 first-trial
> 的 lio_only + `nav2_params_terrain_static.yaml`，实际取值以 `config_sources/` 与
> `sentry_bringup/LAUNCH_ARGS.md` 为准；第 0 章的 odom_bridge、3.1/4.4 的 AMCL 与 `/scan`
> 不属于当前主链，terrain_static 刻意使用 `allow_unknown: false`。下文 MPPI/Smac 参数已按
> 已安装 Nav2 1.1.20 头文件核对，删去了该版本不读取的键。

---

## 0. 传感器与里程计配置（部署前必读）

sisyphus_nav 依赖外部里程计系统提供 `odom → fake_yaw_base` 运动估计。当前架构下，里程计来源是 **Point-LIO**（Livox Mid-360 激光惯导里程计），通过 `odom_bridge` 桥接节点转换为 Nav2 期望的 TF 帧名。

### 0.1 雷达安装方向

Mid-360 雷达的实际安装方式直接影响 Point-LIO 的外参标定和 IMU 重力校准。

| 安装参数 | URDF 定义 | 实际部署 |
|----------|-----------|----------|
| 安装位置 | `big_yaw_link` 上, x=0.08, z=0.04 | **与 yaw 同轴安装在上方** |
| 安装朝向 | `rpy=(0, 0, 0)` 水平朝前 | **倒置安装**（顶部朝下） |

**部署必做**：根据实际安装修改以下参数：

1. **`sentry_description/urdf/sentry.urdf.xacro`** 中 `mid360_frame` 的 `xyz` 和 `rpy` 必须反映实际安装位置和朝向。倒置安装时 `rpy` 通常是 `(π, 0, 0)` 或根据实际翻转轴设定。

2. **Point-LIO 外参**：`point_lio/config/mid360.yaml` 中：
   ```yaml
   mapping:
     extrinsic_T: [-0.011, -0.02329, 0.04412]  # LiDAR → IMU 外参平移
     extrinsic_R: [1,0,0, 0,1,0, 0,0,1]        # LiDAR → IMU 外参旋转
   ```
   如果雷达安装位置/朝向与 URDF 中定义不同，需要重新标定 `extrinsic_T` 和 `extrinsic_R`。

### 0.2 IMU 重力校准

Mid-360 的内置 IMU 在设备倒置安装时，静止状态下的重力矢量与标准安装不同。Point-LIO 依赖正确的 `gravity_init` 参数来完成 IMU 初始对准。

**关键参数**（在 `point_lio/config/mid360.yaml` 中）：

```yaml
mapping:
  imu_topic: "livox/imu"
  gravity: [0.0, 0.0, -9.810]         # 期望对齐后的重力方向
  gravity_init: [0.0, 0.0, -9.810]    # IMU 帧下静止时的实测重力矢量 ⚠️ 部署前必须实测修改
```

**校准方法**：

1. 将机器人静止放在水平地面上。
2. 启动 Livox 驱动和 Point-LIO（不需要运动）：
   ```bash
   ros2 launch sisyphus_nav sisyphus_bringup.launch.py map:=""
   ```
3. 读取 IMU 的静止加速度数据：
   ```bash
   ros2 topic echo /livox/imu --once
   # 查看 linear_acceleration 字段的 x, y, z 均值
   ```
4. 将测得的三轴加速度值填入 `gravity_init`。例如，倒置安装时重力方向反转，典型值为 `[0.0, 0.0, 9.810]`（Z 轴向上）或根据实际测量调整。

> **不校准的后果**：IMU 初始姿态估计错误，导致 Point-LIO 里程计漂移严重，地图歪斜，AMCL 定位无法收敛。

### 0.3 里程计链路

完整里程计数据流：

```
Livox Mid-360 LiDAR
    │
    ▼
Point-LIO (pointlio_mapping)
    │  发布 topic: /aft_mapped_to_init
    │  frame_id = "camera_init", child_frame_id = "body"
    │  发布 TF: camera_init → aft_mapped
    │
    ▼
odom_bridge (sisyphus_nav)
    │  订阅 /aft_mapped_to_init
    │  重发布 topic: /odom  (frame_id = "odom", child = "fake_yaw_base")
    │  广播 TF: odom → fake_yaw_base
    │
    ▼
AMCL (nav2_amcl)
    │  消费 /odom topic 做运动预测
    │  消费 /scan 做激光匹配
    │  发布 TF: map → odom
    │
    ▼
Nav2 控制器（MPPI）
    │  消费 TF: fake_yaw_base, odom, map
    │  输出 /cmd_vel_nav2_result
```

**帧名对应关系**：

| Point-LIO 帧 | Nav2 期望帧 | 含义 |
|-------------|-------------|------|
| `camera_init` | `odom` | 里程计原点（世界固定） |
| `body` | `fake_yaw_base` | 机器人底盘中心（剥离云台旋转） |

### 0.4 启动前 TF 树验证

启动系统后立即验证 TF 链完整：

```bash
ros2 run tf2_tools view_frames
# 检查生成的 frames.pdf，确认包含:
#   map → odom → fake_yaw_base → big_yaw_link
#   camera_init → body  (Point-LIO 内部)
#   fake_yaw_base → big_yaw_link (sentry_frame_adapter)

# 确认 odom_bridge 正常工作
ros2 topic echo /odom --once
# 应看到 frame_id = "odom", child_frame_id = "fake_yaw_base"
```

---

## 1. 前置检查

在开始调参之前，确认以下条件已满足：

- **构建通过**：
  ```bash
  colcon build --packages-select sisyphus_nav
  ```
- **环境已加载**：
  ```bash
  source /opt/ros/humble/setup.zsh
  source install/setup.zsh
  ```
- **机器人描述已加载**：TF 树中必须包含 `map → odom → fake_yaw_base → big_yaw_link` 完整链路。
  ```bash
  ros2 run tf2_tools view_frames
  # 检查生成的 frames.pdf，确认链路完整
  ```
- **LiDAR 数据正常**：
  ```bash
  ros2 topic echo /scan --once
  ```

---

## 2. 必须填写的参数（部署前必填）

### 2.1 地图路径

`map` 参数必须指向实际部署场地的 `.yaml` 地图元数据文件（同目录下需有对应的 `.pgm`/`.png` 栅格图）。

```bash
# 启动时指定地图
ros2 launch sisyphus_nav sisyphus_bringup.launch.py map:=/path/to/map.yaml

# 验证地图已加载
ros2 topic echo /map_metadata --once
```

> **常见坑**：地图文件路径含空格或中文时可能加载失败，建议使用绝对路径且不含特殊字符。

### 2.2 机器人尺寸

| 参数 | 当前值 | 说明 |
|------|--------|------|
| `robot_radius` | 0.25 m | 根据实际底盘外廓半径调整 |
| `inflation_radius` | 0.45 m | 建议 = `robot_radius` + 0.20 m |
| `cost_scaling_factor` | 2.0 | 值越小 → 代价衰减越平缓 → 绕行越远越安全 |

**调整原则**：

- `robot_radius` 应略大于实际底盘外廓半径（加 2-3 cm 余量）。
- `inflation_radius` 决定机器人与障碍物的最小间距。增大此值会让机器人更保守地绕行。
- `cost_scaling_factor` 控制膨胀层代价的衰减速率。值越小，远离障碍物时代价下降越慢，机器人会更倾向于远离障碍物行驶。

### 2.3 速度限制

| 参数 | 当前值 | 说明 |
|------|--------|------|
| MPPI `vx_max` | 1.5 m/s | 最大前进速度 |
| MPPI `vx_min` | -0.5 m/s | 最大后退速度（允许小幅后退） |
| MPPI `vy_max` | 0.8 m/s | 横向速度，Humble 按 ±vy_max 对称限幅（没有 `vy_min`）；差速底盘设为 0 |
| MPPI `wz_max` | 0.0 rad/s | 同样按 ±wz_max 对称限幅；本仓底盘旋转由 `/cmd_spin` 独立拥有 |

> **实车首次测试时，建议全局降速 50%**：将 `vx_max` 降到 0.5-0.8 m/s，确认安全后再逐步提升。

---

## 3. 关键调优参数

### 3.1 定位质量（AMCL）

| 参数 | 当前值 | 调优建议 |
|------|--------|----------|
| `min_particles` | 500 | 定位漂移严重时增大 |
| `max_particles` | 3000 | 漂移严重 → 5000；CPU 不足 → 1000 |
| `update_min_d` | 0.1 m | 每移动 0.1 m 更新一次粒子 |
| `update_min_a` | 0.1 rad | 每旋转 0.1 rad 更新一次粒子 |
| `laser_model_type` | `likelihood_field` | 对 Mid360 等单线雷达最优 |
| `laser_likelihood_max_dist` | 2.0 m | 激光有效匹配距离 |

**定位漂移排查**：

1. 确认 `/scan` 数据频率正常（≥10 Hz）。
2. 确认 `map → odom` TF 由 AMCL 正常发布。
3. 如果环境特征少（长走廊、空旷场地），增大 `max_particles` 和 `laser_likelihood_max_dist`。
4. 如果 CPU 占用过高，降低粒子数并增大 `update_min_d` / `update_min_a`。

### 3.2 路径规划（SmacPlanner2D）

| 参数 | 当前值 | 调优建议 |
|------|--------|----------|
| `max_planning_time` | 2.0 s | 复杂地图可增到 5.0 s |
| `cost_travel_multiplier` | 2.0 | 增大 → 更积极绕行高 cost 区域 |
| `downsample_costmap` | `true` | 开启可降低计算量 |
| `downsampling_factor` | 2 | 降采样因子 |

`analytic_expansion_*` 只属于 Hybrid/Lattice 规划器；SmacPlanner2D 不读取，已从配置删除。
terrain_static 的 `downsample_costmap` 当前为 `false`（见配置注释中的 SIGSEGV 记录）。

**规划失败排查**：

- 确认 `allow_unknown: true` 已开启。
- 确认 `track_unknown_space: true` 已在 global_costmap 中设置。
- 如果规划超时，先增大 `max_planning_time`，再考虑降低分辨率或增大 `downsampling_factor`。

### 3.3 控制器（MPPI）

MPPI 是 sisyphus_nav 的核心控制器，以下参数对行为影响最大：

| 参数 | 当前值 | 说明 |
|------|--------|------|
| `batch_size` | 500 | 降到 300 可提升性能，升到 800 可提升质量 |
| `time_steps` | 40 | 预测步数 |
| `model_dt` | 0.05 s | 预测步长 → 预测窗口 = 40 × 0.05 = 2.0 s |
| `temperature` | 0.3 | 越低越贪婪（更激进接近最优），越高越探索（更平滑但可能绕路） |

MPPI 1.1.20 没有 `lookahead_dist`（那是 RPP 的参数），已从配置删除。

**关键 Critic 权重**：

| Critic | 当前值 | 说明 |
|--------|--------|------|
| `ObstaclesCritic.repulsion_weight` | 1.5 | 非致命代价区的排斥权重 |
| `ObstaclesCritic.critical_weight` | 20.0 | 离障距离小于 `collision_margin_distance`（0.1 m）时的加罚权重 |
| `ObstaclesCritic.collision_cost` | 100000.0 | 轨迹点落在致命格时的代价 |
| `PathAlignCritic.cost_weight` | 10.0 | 控制路径跟随紧密度 |

`ObstaclesCritic` 在 Humble 1.1.20 中**不读取 `cost_weight`**（该类没有 weight 成员），旧文档
称其为“最关键参数”是错误的，调它不改变行为。

**critic 与 costmap 膨胀尺度不一致（待现场 A/B，未改默认值）**：ObstaclesCritic 从自身命名空间读取
`cost_scaling_factor`、`inflation_radius` 来由代价反算离障距离；本仓未配置，取默认 10.0/0.55，
而 costmap 膨胀层是 2.0/0.45。按 `obstacles_critic.cpp` 的反算式，critic 得到的离障距离约为真实值的
0.2 倍，整条膨胀带都会落入 critical 加罚区。这是窄路“微调”的代码层候选机理，改默认值前需同场对照。

**调优策略**：

- **机器人撞障碍物**：先确认障碍确实进入 costmap；再增大 `inflation_radius` 或 `repulsion_weight`。
- **机器人绕路太多 / 窄路犹豫**：先核对上面的 critic 与 costmap 尺度是否一致，再考虑降低 `cost_scaling_factor`。
- **路径跟随抖动**：增大 `PathAlignCritic.cost_weight`，或降低 `temperature`。
- **运动不平滑**：增大 `temperature`（如 0.5），或增大 `batch_size`。

### 3.4 代价地图

| 参数 | 当前值 | 说明 |
|------|--------|------|
| `global_costmap.resolution` | 0.05 m | 精度和性能的平衡点 |
| `local_costmap` 窗口 | 5 m × 5 m | 局部代价地图范围 |
| `inflation_radius` | 0.45 m | 机器人半径 + 安全距离 |

**代价地图调优**：

- 增大 `inflation_radius` → 机器人更保守，远离障碍物。
- 降低 `cost_scaling_factor` → 势场更平缓，机器人绕行距离更远。
- 如果局部代价地图更新延迟高，可降低 `local_costmap` 分辨率到 0.1 m。

---

## 4. 常见问题排查

### 4.1 机器人不走

按以下顺序排查：

```bash
# 1. 检查控制器是否在输出速度
ros2 topic echo /cmd_vel_nav2_result

# 2. 检查 TF 树完整性
ros2 run tf2_tools view_frames

# 3. 检查 map → odom 是否由 AMCL 发布
ros2 topic echo /tf --once | grep -A2 "map"

# 4. 确认导航和定位节点都在 active 状态
ros2 lifecycle list /amcl
ros2 lifecycle list /controller_server
ros2 lifecycle list /planner_server
```

**常见原因**：

- TF 树断裂（缺少 `map → odom` 或 `odom → fake_yaw_base`）。
- 导航目标点在障碍物内或代价地图未知区域。
- 控制器输出被 `progress_checker` 判定为无进展而中止。

### 4.2 机器人撞障碍物

1. **增大避障权重**：调 `ObstaclesCritic.repulsion_weight` / `critical_weight`（`cost_weight` 对该 critic 无效）。
2. **增大膨胀半径**：`inflation_radius` 从 0.45 提升到 0.55-0.65。
3. **降低代价衰减**：`cost_scaling_factor` 从 2.0 降到 1.5，让势场更平缓。
4. **检查 LiDAR 数据**：确认 `/scan` 覆盖了机器人前方和侧方的障碍物。

### 4.3 路径规划慢/失败

1. **检查地图空洞**：确认 `track_unknown_space: true` 已在 global_costmap 中设置。
2. **允许穿越未知区域**：确认 `allow_unknown: true`。
3. **增大规划超时**：`max_planning_time` 从 2.0 增到 5.0。
4. **降低计算量**：开启 `downsample_costmap: true`，设置 `downsampling_factor: 2` 或更高。
5. **检查起点/终点**：确认起点和终点都不在障碍物或未知区域内。

### 4.4 定位丢失

1. **手动重定位**：在 rviz2 中使用 "2D Pose Estimate" 按钮发布初始位姿。
2. **增加粒子数**：`max_particles` 从 3000 增到 5000。
3. **检查激光数据**：
   ```bash
   ros2 topic echo /scan --once
   # 确认数据频率和内容正常
   ```
4. **检查地图匹配**：确认地图与实际环境一致，地图分辨率不宜过低。

---

## 5. 部署检查清单

在正式部署前，逐项确认：

- [ ] 地图文件路径正确且可读（`.yaml` 和栅格图都在）
- [ ] `robot_radius` 与实际底盘匹配（含 2-3 cm 余量）
- [ ] 实车首次测试速度限制在 0.5 m/s 以内
- [ ] TF 树完整（`map → odom → fake_yaw_base → big_yaw_link`）
- [ ] LiDAR 数据正常发布到 `/scan`
- [ ] AMCL 粒子收敛（rviz2 中粒子云集中在机器人周围）
- [ ] 导航目标点可在 rviz2 通过 Nav2 Goal 按钮发布
- [ ] `ObstaclesCritic` 的 `cost_scaling_factor`/`inflation_radius` 与 costmap 膨胀层一致，或已记录不一致的理由
- [ ] `inflation_radius` ≥ `robot_radius` + 0.20 m
- [ ] `cmd_vel_nav2_result` 话题有数据输出
- [ ] BackUpFreeSpace 行为插件已正确配置（`pb_nav2_behaviors/BackUpFreeSpace`）
- [ ] 运行 `verify_params.sh` 全部通过