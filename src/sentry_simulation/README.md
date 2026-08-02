# sentry_simulation

Ignition Gazebo (Fortress / gz-sim 6) 仿真，用于在没有实车时验证导航链的**感知几何**。

## 为什么需要它

本仓有一类 bug 只能在"点云真实存在且几何正确"时暴露。典型例子是 costmap 高度门错位：
`IntensityVoxelLayer` 按 **odom 绝对 z** 过滤障碍，而 Point-LIO 的 `camera_init` 原点在
IMU 处（离地 0.49690 m）。如果 `loam_interface` 的坐标前缀是单位变换，地面点的 z 就
落在 −0.497 附近、被 `min_obstacle_height: 0.0` 全部丢弃，local 障碍层只剩 3 mm 有效
切片、近乎恒空 —— 但**每个节点都在跑、路径也照样规划出来**。频率级、存在性级的检查
（话题有没有、节点起没起）全部通过，只有"车前放个箱子，costmap 里出不出现 LETHAL"
这一条判据能抓到它。

`nav2_loopback_sim` 那类 loopback 仿真不提供传感器数据（只喂 StaticLayer），验不到
这一维，所以这里用带 `gpu_lidar` 的完整物理仿真。

## 几何契约（重要）

`models/sentry/model.sdf` 的雷达安装位姿必须与 `sentry_description/urdf/sentry.urdf.xacro`
逐字一致，由 `test/test_sim_geometry_matches_urdf.py` 强制：

| 量 | 值 | 来源 |
|---|---|---|
| `big_yaw` 离地 | 0.36 m | URDF `big_yaw_joint` 0.20 + `fake_yaw_base` 离地 0.16 |
| mid360 安装偏移 | `xyz="0 0.18 0.18"` | URDF `big_yaw_link_to_mid360_frame` |
| mid360 安装倾角 | `rpy="-1.013416985 0 0"`（−58.0645°） | 同上 |
| IMU 外参 | `xyz="0.011 0.02329 -0.04412"` | Livox 官方 IMU-点云外参 |
| **IMU 离地** | **0.49690 m** | 以上累乘，等于 `loam_interface` 的落地平移量 |

上游 pb2025 的同名模型把 mid360 挂在 `gimbal_yaw` 上、IMU 离地 0.3806 m。直接沿用会让
仿真的 odom 原点高度与本仓配置里的 +0.4969 不匹配，仿真结论无法迁移到实车 —— 那正是
原始 bug 逃过历次验证的同类盲区。

与上游的其他有意差异：只用 Ignition 自带 `mecanum-drive-system`（不依赖上游
`rmoss_gz_plugins`），不建模云台 pitch、装甲板、发射机构、灯条。

## 接口原则

仿真只负责把传感器数据送上 ROS 话题，**不启动定位与导航** —— 那两者复用实车 launch，
差异只允许出现在 `use_sim_time` 和 profile 选择上。话题名与实车一致：

| 话题 | 类型 | 说明 |
|---|---|---|
| `/livox/lidar/pointcloud` | `PointCloud2` | 与实车 `xfer_format=4` 的 PointCloud2 侧输出同名 |
| `/livox/imu` | `Imu` | 经 `sentry_sensor_pipeline` 规范化为 `/sensor/mid360/imu` |
| `/clock` | `Clock` | 所有节点以 `use_sim_time:=true` 运行 |
| `/sim/odometry_gt` | `Odometry` | **仅作对照真值**，不接入导航链 |
| `/cmd_vel_sim` | `Twist` | `cmd_vel_adapter` 输出重映射到此 |

真值 odom 刻意不占用 `/odom`：否则导航链就绕过了 Point-LIO → pose_adapter 这条被验证
对象，仿真变成自证。

## 世界

`worlds/height_gate_test.sdf` 的障碍高度是为高度门判据挑的：

| 模型 | 离地高度 | 修复前预期 | 修复后预期 |
|---|---|---|---|
| `obstacle_low` | 0 ~ 0.30 m | 完全不可见 | 必须出现 LETHAL |
| `obstacle_mid` | 0 ~ 0.90 m | 仅 3 mm 切片，几乎不可见 | 整体可见 |
| `obstacle_tall` | 0 ~ 1.80 m | 只见顶部一小段 | 整体可见 |
| `room_walls` | 0 ~ 2.00 m | 只见 0.5~1.0 m 带 | 整体可见 |

`obstacle_low` 是最灵敏的判据：它整体位于修复前的窗口之外。

## 运行

> 操作步骤、启动时序解释和判据失败时的排查见 `docs/guide/01-仿真验证.md`。
> 本文只说这个包**是什么、为什么这么建**。

一条命令起全链（仿真 + 传感器契约层 + Point-LIO + terrain + Nav2）：

```bash
ros2 launch sentry_simulation simulation_bringup.launch.py
```

分开起（调试单环节时用）：

```bash
# 终端 1：仅仿真（无头；带 GUI 加 headless:=false）
ros2 launch sentry_simulation gazebo.launch.py

# 终端 2：传感器契约层（IMU frame 规范化）
ros2 launch sentry_sensor_pipeline mid360_pipeline.launch.py use_sim_time:=true

# 终端 3：定位（仿真专用 Point-LIO 配置）
ros2 launch sentry_localization localization.launch.py \
  use_sim_time:=true localization_mode:=lio_only \
  point_lio_cfg:=$(ros2 pkg prefix sentry_localization)/share/sentry_localization/config/point_lio_mid360_simulation.yaml

# 终端 4：terrain 障碍链 + Nav2（use_sim_time 会自动选 nav2_params_simulation.yaml）
ros2 launch sisyphus_nav sisyphus_bringup.launch.py \
  use_sim_time:=true start_terrain_obstacles:=true start_localization:=false use_rviz:=false
```

## 高度门判据

```bash
ros2 run sentry_simulation verify_height_gate
```

退出码 0 = 障碍点穿过了高度门与 intensity 门。实测的 A/B 结果（Ignition Fortress
6.16，`height_gate_test` 世界）：

| `loam_interface` 前缀 | terrain 点数 | z 范围 | 地面 z | 窗 `[0, 2]` 内 |
|---|---|---|---|---|
| 单位变换（修复前） | 217 | −0.734 … −0.004 | −0.685 | **0（0.0%）** |
| 落地平移 +0.4969（修复后） | 1862 | −0.120 … 0.637 | −0.027 | **571（30.7%）** |

修复前**没有任何**障碍点通过高度门，而节点全在跑、路径照样规划 —— 这就是为什么
频率级/存在性级检查抓不到它。

同一条链上还实测确认了 Point-LIO 的 odom 语义：`/aft_mapped_to_init` 的 frame 是
`camera_init`，`/cloud_registered` 里地面点落在 **z ≈ −0.494**，与 URDF 推算的 IMU
离地 0.49690 m 吻合到 3 mm。这是"odom 原点在 IMU 处"这一前提的直接证据。

末端确认（修复后，`/local_costmap/costmap_raw`）：

```
lethal(254)=15  inscribed(253)=516  inflated(1..252)=686  free(0)=8783
```

即 Gazebo 里的箱子确实变成了 MPPI 会规避的 LETHAL 栅格。注意 `/local_costmap/costmap`
（`OccupancyGrid`）发布的是 0~100 的缩放视图，看不到 253/254 原值，判断 LETHAL 要看
`costmap_raw`。

## 本次仿真接入过程中发现的真实缺陷

仿真第一次跑通就暴露了一个此前静态审查没发现、且**同样影响实车**的配置错误：

`ObstaclesCritic.consider_footprint: true` 要求 costmap 提供 polygon footprint，而四个
profile 的 costmap 都用 `robot_radius`。不匹配会让 `controller_server` 在 activate 阶段抛
`Considering footprint in collision checking but no robot footprint provided in the costmap`，
`lifecycle_manager` 随即 abort 整个 bringup —— 现象是"节点都起来了但全都不 active"，很容易
误判成 TF 或时间同步问题。上游 pb2025 同样用 `robot_radius` 且不设此项（默认 false）。
已在四个 profile 统一改为 `false` 并加回归测试。

## 控制闭环（2026-07-27 已通过）

导航闭环**没有独立的"反馈话题"**，环是通过物理世界闭合的：

```
Nav2 规划 -> /cmd_vel_nav2_result -> cmd_vel_adapter -> /cmd_vel_sim
  -> Gazebo mecanum 底盘运动 -> 雷达/IMU 观测到自身运动
  -> Point-LIO -> pose_adapter -> /odom + TF -> Nav2 下一周期读到新位姿
```

车不动则 LIO 永远观测到静止、Nav2 永远读到同一位姿，环是断的。

判据实测通过（`verify_nav_loop`，退出码 0）：

```
start (-0.010, -0.156) -> goal (3.00, 0.00)
final (3.122, -0.152)  距目标 0.195 m (容差 0.35)
cmd_vel 1896 条, max 0.639 m/s   最近障碍 1.600 m (阈值 0.3)
PASS: 车被指令驱动、走到了目标、且全程避开障碍
```

### 打通过程中修掉的六个真实缺陷

全部属于"SDF 校验 Valid、插件正常、话题有发布者，但车不动"的高误导性故障：

| 缺陷 | 症状 | 修法 |
|---|---|---|
| bringup 没启动 `cmd_vel_adapter` | 速度停在 `/cmd_vel_nav2_result`，环断开 | 补启动（复用实车节点） |
| `robot_state_publisher` 起得太晚 | 两个 adapter 卡在 `big_yaw_link does not exist`，cmd_vel **501 条全为零** | RSP 移到最先启动 |
| 缺 `base_to_chassis` fixed joint | 整车自由落体到 z ≈ −19000 m | 补该 joint |
| mecanum 的 `<topic>` 被静默忽略 | 轮子关节角恒 0 | Ignition 6 硬编码 `/model/<name>/cmd_vel` |
| chassis 碰撞体贴地 | 底盘坐地、轮子不承重、无牵引 | 碰撞体压矮上抬 |
| `chassis_to_big_yaw` 写成 revolute | 云台变自由摆，向 TF 注入 32.9° 假 yaw，车原地打转 | 改 fixed |

### 仿真的运动学限制（决定判据怎么写）

V1 架构 + 当前模型的交集使车**只能沿固定朝向直进/直退**：

1. MPPI 的 `wz_max/wz_min` 都是 0 —— V1 里底盘转向不归 Nav2、由 `/cmd_spin` 独立拥有，
   而仿真里**没有任何节点发布 `/cmd_spin`**。
2. 仿真底盘**做不到纯横移**：mecanum 插件确实按 `-,+,+,-` 驱动四轮（实测各轮
   ±13.33 rad/s 完全正确），但圆柱/球体近似都无法把该模式转成侧向推力，真麦轮靠
   斜置滚子实现（上游用带滚子的 `wheel_*.dae` 网格 + 自定义 `MecanumDrive2`）。

所以要求绕障或侧移的目标会让 MPPI 持续规划它执行不了的运动，车停在障碍旁原地内耗
并触发 `progress_checker` abort。实测对照：目标 (4.0, 0.9) 时车稳定停在 x≈1.565、距
`obstacle_low` 0.418 m 不动；把该障碍移出 +x 直线后，同一套链路走到 3.92、距目标
0.082 m 达成。因此判据取正前方直线目标，`obstacle_low` 也从 (2.0, 0) 移到 (2.0, 1.6)
——它仍在雷达视野内，高度门判据不受影响。

**要验小陀螺/绕障**：先给 `chassis_to_big_yaw` 加 `JointController`、给 `/cmd_spin` 接
发布者，并在 mecanum 插件前补一级 `big_yaw_link -> chassis` 旋转。

## 已知限制

- 仿真的 `gpu_lidar` 出的是规则网格点云，没有 Livox 的非重复扫描图样，也没有逐点
  时间戳。Point-LIO 在实车订阅 `/livox/lidar` 的 `CustomMsg` 以保留逐点时间，仿真只能
  喂 `PointCloud2`。这是仿真与实车唯一的接口差异。
- 因此仿真**不能**用于验证与逐点去畸变、扫描图样相关的行为（高速运动下的畸变补偿、
  稀疏扫描下的特征提取稳定性）。它验的是几何与接线，不是 LIO 精度。
- IMU 无噪声/无偏置模型，Point-LIO 在仿真里的收敛表现优于实车，不能据此判断实车定位
  精度是否够用。
