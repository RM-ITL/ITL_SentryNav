# Sisyphus Nav

基于 Nav2 的哨兵导航方案，完整替代 sentry_nav2。

## 核心改进（vs sentry_nav2）

| 模块 | sentry_nav2 | **Sisyphus Nav** |
|---|---|---|
| 全局规划器 | NavfnPlanner（Dijkstra） | **SmacPlanner2D**（A* + 代价感知） |
| 局部控制器 | DWB | **MPPI**（采样 MPC，`motion_model: Omni`） |
| 行为树 | 无恢复（仅规划+跟随） | **RoundRobin 恢复**：清双 costmap → 自由空间倒车 → 等待 |
| 恢复倒车 | 标准 BackUp | **BackUpFreeSpace**（pb 增强插件，注册在 `backup` 槽位） |
| 代价图 | 基础 ObstacleLayer | **IntensityVoxelLayer**（terrain 点云，默认启用） |

> **V1 已移除 `Spin` 恢复**：底盘 yaw 由 `/cmd_spin` 独立拥有，MPPI 的 `wz_max/wz_min`
> 均为 0，Nav2 输出的 `angular.z` 在 `cmd_vel_adapter` 里不透传，因此 `Spin` 恢复不可能
> 产生任何实际转动（见 `docs/DECISIONS.md` L 维度）。恢复动作挂在 `RoundRobin` 下而不是
> 平铺在 `ReactiveFallback` 里——后者会因 `ClearEntireCostmap` 每 tick 返回 SUCCESS 而
> 短路，使 `BackUp`/`Wait` 永不可达（D3）。
>
> `behavior_plugins` 还注册了 `drive_on_heading`，但当前两棵 BT 都没有调用它；它是可用
> 但未接线的插件，不要读成"恢复流程里包含 DriveOnHeading"。

## 快速开始

本包一般**不单独启动**——正常入口是 `sentry_bringup/competition.launch.py`，它会以
`start_localization:=false start_odom_bridge:=false start_robot_state_publisher:=false`
include 本包的 `sisyphus_bringup.launch.py`。

```bash
# 构建
cd /home/wzoun/E_Drive/Linux_Data/Workspace/ros2/ITL_SentryNav
colcon build --packages-select sisyphus_nav --symlink-install
source install/setup.zsh

# 正常入口（整栈）
ros2 launch sentry_bringup competition.launch.py use_rviz:=false

# 仅本包（调试用；需自行保证 TF 与 /odom 已就绪）
ros2 launch sisyphus_nav sisyphus_bringup.launch.py map:=/path/to/map.yaml

# 验证
./install/sisyphus_nav/lib/sisyphus_nav/verify_params.sh
```

## 参数 profile 的选择规则

`sisyphus_bringup._select_params_file` 三级优先级，**不是**总是用 `nav2_params.yaml`：

| 条件 | 选中的 profile | 障碍源 |
|---|---|---|
| 显式传 `params_file` | 该文件 | — |
| 否则 `start_map_server:=true` | `nav2_params_terrain_static.yaml` | terrain + static layer |
| 否则 `start_terrain_obstacles:=true` | `nav2_params_terrain.yaml` | terrain，rolling global |
| 否则 | `nav2_params.yaml` | **`/scan`——本车不存在该话题** |

`competition.launch.py` 默认传 `start_map_server:=use_static_map`（默认 true），因此
**默认运行时 profile 是 `nav2_params_terrain_static.yaml`**。`nav2_params.yaml` 是极少
运行的回退分支，文件头带安全警告：选中它时 Nav2 会在没有任何真实障碍输入的情况下照常
输出控制量。`use_sim_time:=true` 时改选 `nav2_params_simulation.yaml`。

## 操作手电脑远程 RViz

NUC 只运行导航，启动时保持 `use_rviz:=false`。操作手电脑构建一次本包后，在仓库根目录执行：

```bash
./nav.sh local-rviz true
```

也可以直接使用布尔 launch 参数：

```bash
ros2 launch sisyphus_nav local_rviz.launch.py use_local_rviz:=true
```

该入口显示 NUC 正在发布的 `/map`、TF、机器人模型、`/odom`、全局/局部 costmap、`/plan` 和 footprint，并通过 Nav2 Goal 工具发送 `NavigateToPose`。四路 PointCloud2 已配置但默认关闭，避免无线链路被大流量点云占满。笔记本和 NUC 必须位于允许 DDS 发现的网络，且 `ROS_DOMAIN_ID` 一致；详细操作和排障见 `docs/current/远程RViz与Goal下发.md`。

## 文件结构

```
sisyphus_nav/
├── config/
│   ├── nav2_params_terrain_static.yaml   # 默认运行时 profile（terrain + static layer）
│   ├── nav2_params_terrain.yaml          # use_static_map:=false 时的 rolling global
│   ├── nav2_params_simulation.yaml       # use_sim_time:=true；由实车配置派生，测试逐键断言
│   ├── nav2_params.yaml                  # /scan 回退 profile，文件头带"无障碍输入"警告
│   └── nav2_legacy_validation_overrides.yaml  # 旧 C 板临时验证：XY-only + 0.35 m/s + wz=0
├── behavior_trees/
│   ├── navigate_w_recovery.xml                 # NavigateToPose，读 {goal}
│   └── navigate_through_poses_w_recovery.xml   # NavigateThroughPoses，读 {goals} 数组
├── launch/
│   ├── sisyphus_bringup.launch.py   # 主入口，含 profile 选择与缺图 fail-fast
│   ├── navigation.launch.py         # Nav2 生命周期节点
│   ├── localization.launch.py       # AMCL + map_server（competition 下不启动）
│   └── local_rviz.launch.py         # 操作手电脑上的独立 RViz 入口
├── rviz/
│   ├── remote_navigation.rviz       # 远程导航与 Goal 配置
│   └── mid360_raw.rviz              # 只看原始点云，Fixed Frame=mid360_frame
├── src/odom_bridge.cpp              # legacy 回退 TF 路径，competition 下禁用
├── scripts/verify_params.sh         # 参数验证脚本
└── docs/TUNING_GUIDE.md             # 参数调优指南
```

> 改 `rviz/*.rviz` 后务必 `git diff` 检查：`--symlink-install` 会让运行中的 RViz 把勾选
> 状态写回源码，已经因此导致过一次测试失败。

## 对外接口

| Topic | 方向 | 类型 | 说明 |
|---|---|---|---|
| `cmd_vel_nav2_result` | 输出 | `geometry_msgs/Twist` | Nav2 控制器速度输出（`fake_yaw_base` 语义）。`angular.z` 恒 0，且下游不透传 |
| `/terrain_map`、`/terrain_map_ext` | 输入 | `sensor_msgs/PointCloud2` | **默认障碍源**，经 `IntensityVoxelLayer` 进 costmap |
| `scan` | 输入 | `sensor_msgs/LaserScan` | 仅 `nav2_params.yaml` 回退 profile 使用；**本车没有这个话题** |
| `map` | 输入 | `nav_msgs/OccupancyGrid` | `use_static_map:=true` 时由独立 map_server 提供 |
| `odom` | 输入 | `nav_msgs/Odometry` | 来自 `pose_adapter`；Point-LIO 不填 twist，速度反馈恒零 |
| `tf` / `tf_static` | 输入/输出 | TF2 | `map→odom→fake_yaw_base` 变换链，本包不拥有其中任何一条边 |

## 构建依赖

- ROS 2 Humble
- Nav2 全部核心包
- pb_nav2_plugins（BackUpFreeSpace 行为插件）

## 许可

Apache License 2.0
