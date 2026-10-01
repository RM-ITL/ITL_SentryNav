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

> **V1 已移除 `Spin` 恢复**：底盘 yaw 由 `/cmd_spin` 独立拥有，MPPI 的 `wz_max`
> 为 0（Humble 按 ±wz_max 对称限幅），Nav2 输出的 `angular.z` 在 `cmd_vel_adapter` 里不透传，因此 `Spin` 恢复不可能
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
colcon build --packages-select sisyphus_nav --symlink-install
source install/setup.zsh

# 验证参数
./install/sisyphus_nav/lib/sisyphus_nav/verify_params.sh
```

启动命令与现场流程见 `docs/guide/README.md`；launch 参数见
`src/sentry_bringup/LAUNCH_ARGS.md`。

## 参数维护

四个 `config/nav2_params*.yaml` 的值由 `config_sources/` 管理，公共值与场景差异分开。
开发工具 `scripts/compose_nav2_params.py` 可检查一致性、展开 profile 和显示每个参数来源；
构建时拒绝过时产物，安装和 ROS 启动仍读取普通完整 YAML。合并规则见 `config_sources/README.md`。
运行时 launch/CLI 覆盖保持不变，最终参数应以现场录包快照为准。

## 参数 profile 的选择规则

`sisyphus_bringup._select_params_file` 按下列优先级选择配置：

| 条件 | 选中的 profile | 障碍源 |
|---|---|---|
| 显式传 `params_file` | 该文件 | — |
| 否则 `start_map_server:=true` | `nav2_params_terrain_static.yaml` | terrain + static layer |
| 否则 `use_sim_time:=true` | `nav2_params_simulation.yaml` | terrain，rolling global |
| 否则 `start_terrain_obstacles:=true` | `nav2_params_terrain.yaml` | terrain，rolling global |
| 否则 | `nav2_params.yaml` | **`/scan`——本车不存在该话题** |

`competition.launch.py` 默认传 `start_map_server:=use_static_map`（默认 true），因此
**默认运行时 profile 是 `nav2_params_terrain_static.yaml`**。`nav2_params.yaml` 是极少
运行的回退分支，文件头带安全警告：选中它时 Nav2 会在没有任何真实障碍输入的情况下照常
输出控制量。节点时钟由 launch 单独覆盖；使用仿真时钟不会撤掉已请求的静态地图约束。

静态 profile 的局部与全局图都按 `static_layer → intensity_voxel_layer → inflation_layer`
加载同一 `/map`，保留未知并膨胀其边界。MPPI 与 BackUpFreeSpace 都读取包含禁行策略的局部图。
Humble 的 max 合并允许 FREE_SPACE 覆盖 NO_INFORMATION，因此该 profile 同时关闭静态层和
地形层的轮廓清空；新鲜地形不能因车体轮廓覆盖而擦掉禁行格。自身回波需在感知输入中处理。

## 操作手电脑远程 RViz

本包提供 `local_rviz.launch.py`（布尔参数 `use_local_rviz`，`false` 是显式 no-op）。
它只启动本机 RViz，**不 include competition 或 Nav2，不持有 NUC 导航进程的生命周期**——
关闭窗口不会停止 NUC 上的导航。

显示 NUC 正在发布的 `/map`、TF、机器人模型、`/odom`、全局/局部 costmap、`/plan` 和
footprint，并通过 Nav2 Goal 工具发送 `NavigateToPose`。四路高频 PointCloud2 已配置但
默认关闭，避免无线链路被点云占满（原始点云实测约 5.2 MB/s）。

> `/odom` 由 `pose_adapter` 以 **Best Effort** QoS 发布，RViz 侧必须同为 Best Effort；
> Reliable 订阅不会降级兼容，会一条都收不到。

启动命令、DDS 环境与跨机排障见 `docs/guide/03-真车导航.md` 第 3、10、11 节。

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
