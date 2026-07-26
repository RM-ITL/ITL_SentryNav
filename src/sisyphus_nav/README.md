# Sisyphus Nav

基于 Nav2 的哨兵导航方案，完整替代 sentry_nav2。

## 核心改进（vs sentry_nav2）

| 模块 | sentry_nav2 | **Sisyphus Nav** |
|---|---|---|
| 全局规划器 | NavfnPlanner（Dijkstra） | **SmacPlanner2D**（A* + 代价感知） |
| 局部控制器 | DWB | **MPPI**（采样 MPC，动态环境最优） |
| 行为树 | 无恢复（仅规划+跟随） | **完整恢复**：清代价图→自旋→自由空间倒车→等待 |
| 恢复倒车 | 标准 BackUp | **BackUpFreeSpace**（pb 增强插件） |
| 代价图 | 基础 ObstacleLayer | 可扩展 **IntensityVoxelLayer** |

## 快速开始

```bash
# 构建
cd /home/wzoun/E_Drive/Linux_Data/Workspace/ros2/ITL_SentryNav
colcon build --packages-select sisyphus_nav --symlink-install
source install/setup.zsh

# 启动（需确保 sentry_description / sentry_frame_adapter / sentry_localization 已就绪）
ros2 launch sisyphus_nav sisyphus_bringup.launch.py map:=/path/to/map.yaml

# 验证
./install/sisyphus_nav/lib/sisyphus_nav/verify_params.sh
```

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
├── config/nav2_params.yaml          # 完整 Nav2 参数（MPPI + Smac + AMCL + costmap）
├── behavior_trees/navigate_w_recovery.xml  # 完整恢复行为树
├── launch/
│   ├── sisyphus_bringup.launch.py   # 主启动入口
│   ├── navigation.launch.py         # Nav2 生命周期节点
│   ├── localization.launch.py       # AMCL + map_server
│   └── local_rviz.launch.py         # 操作手电脑上的独立 RViz 入口
├── rviz/remote_navigation.rviz      # 远程导航与 Goal 配置
├── scripts/verify_params.sh         # 参数验证脚本
└── docs/TUNING_GUIDE.md             # 参数调优指南
```

## 对外接口

| Topic | 方向 | 类型 | 说明 |
|---|---|---|---|
| `cmd_vel_nav2_result` | 输出 | `geometry_msgs/Twist` | Nav2 控制器速度输出（fake_yaw_base 语义） |
| `scan` | 输入 | `sensor_msgs/LaserScan` | LiDAR 数据 |
| `map` | 输入 | `nav_msgs/OccupancyGrid` | 全局代价图使用 |
| `tf` / `tf_static` | 输入/输出 | TF2 | map→odom→fake_yaw_base 变换链 |

## 构建依赖

- ROS 2 Humble
- Nav2 全部核心包
- pb_nav2_plugins（BackUpFreeSpace 行为插件）

## 许可

Apache License 2.0
