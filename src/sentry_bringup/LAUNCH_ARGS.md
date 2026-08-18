# competition.launch.py 参数权威表

本文是 `sentry_bringup/launch/competition.launch.py` 全部 launch 参数的**唯一权威出处**。
其他文档（`docs/guide/`、包 README、learning 章节）引用本文，不复制参数表。

> **下面「参数总表」的表格由 `test/launch_args_doc_test.py` 锁定**：参数名、默认值必须与
> `competition.launch.py` 逐条一致，少一个、多一个、默认值不符都会让测试失败。
> 改 launch 默认值必须同步改这张表。表格格式（`| \`名字\` | \`默认值\` | 说明 |`）不要改。

最近核实：2026-08-09
核实方式：`colcon test --packages-select sentry_bringup`

## 最短用法

默认值已全部收敛到安全侧，**不带任何参数即可启动**：

```bash
ros2 launch sentry_bringup competition.launch.py
```

NUC 上通常只需要多加一个 `use_rviz:=false`，RViz 改在操作手电脑用
`./nav.sh local-rviz true` 起。

## 参数总表

| 参数 | 默认值 | 说明 |
|---|---|---|
| `world` | `full_test_20260719` | 地图 stem，对应 `sentry_localization/maps/<mode>/<world>.yaml`。**必须真实存在**，否则 fail-fast。`slam:=true` 时不生效 |
| `mode` | `reality` | 地图子目录，`reality` 或 `simulation` |
| `slam` | `false` | `true` 切到二维栅格建图链，不启动 Nav2 控制与 bridge |
| `use_static_map` | `true` | 启动独立 `map_server`；**任何情况下都不启动 AMCL** |
| `use_serial` | `false` | 是否请求真实串口。真串口 I/O 尚未实现 |
| `mock_serial` | `true` | bridge 以 mock 模式运行 |
| `start_bridge` | `true` | 是否启动正式 `sentry_bridge`。仅当隔离的旧协议桥独占串口时设 `false` |
| `cmd_vel_output_topic` | `/cmd_vel` | **`safety_gate` 的输出**话题（`big_yaw_link` 语义）；`sentry_bridge` 订阅它 |
| `enable_safety_gate` | `true` | `false` 时门无条件透传，仅用于对照实验。节点仍发布 `/safety_gate/status` |
| `gate_require_bridge` | `true` | 是否要求 `BridgeStatus` 参与速度许可。**默认 true 会导致门拒绝放行**，见下 |
| `legacy_nav_validation` | `false` | 叠加旧 C 板临时验证 profile：XY-only goal checker + `vx/vy` 限 0.35 + `wz=0` |
| `use_odin` | `false` | **只声明不读取，无任何运行时效果**，见下方「死参数」 |
| `use_rviz` | `true` | 是否启动本机 RViz。NUC 上应设 `false` |
| `localization_mode` | `lio_only` | `lio_only` 发恒等静态 `map->odom`；`relocalization` 走 small_gicp + PCD |
| `start_terrain_obstacles` | `true` | 正式障碍链。设 `false` 会退到**没有真实障碍输入**的 profile |
| `nav2_params_file` | `""` | 显式指定 Nav2 参数文件。留空让 `sisyphus_bringup` 按规则选 profile |
| `start_legacy_decision` | `false` | 启动 symlink 的旧 `sentry_decision`，并同时启动 `cmd_spin_bridge` 做类型转换与定频重发 |
| `livox_topic` | `/livox/lidar/pointcloud` | 供 health 监控与规范化使用的 PointCloud2 侧输出 |

## 按用途分组的说明

### 地图与运行模式

`slam:=false`（默认）是导航链，`slam:=true` 是建图链，两者互斥：建图分支只 include
`mapping.launch.py`，**不启动** `localization.launch.py` 和 `sisyphus_bringup`。

因此 `slam:=true` 时 `world` 完全不生效——没有任何环节去读地图 stem，建图产物的命名由
`map_saver_cli -f` 决定。

导航时 `world` 必须指向真实存在的地图。仓内目前只有 `full_test_20260719`。若指向不存在的
stem（例如历史文档里常见的 `corridor`），`sisyphus_bringup` 在 `start_map_server` 分支会
抛 `RuntimeError` 并提示 `./nav.sh deploy-map`。

> 这个 fail-fast 是 2026-07-26 有意加的。在此之前缺图会让 `map_server` 拿不到地图而无法
> activate，整个 Nav2 lifecycle 静默卡住——现象是"节点都起来了但全都不 active"，很容易
> 被误判成 TF 或时间同步问题。宁可立刻报错。

### Nav2 profile 是被间接选中的

没有"选 profile"的参数。`sisyphus_bringup._select_params_file` 三级优先级：

| 条件 | 选中的 profile | 障碍源 |
|---|---|---|
| 显式传 `nav2_params_file` | 该文件 | — |
| 否则 `use_static_map:=true` | `nav2_params_terrain_static.yaml` | terrain + static layer |
| 否则 `start_terrain_obstacles:=true` | `nav2_params_terrain.yaml` | terrain，rolling global |
| 否则 | `nav2_params.yaml` | **`/scan`——本车没有这个话题** |

默认两个开关都是 `true`，所以**默认运行时 profile 是 `nav2_params_terrain_static.yaml`**。

`use_sim_time:=true` 时改选 `nav2_params_simulation.yaml`（由实车配置派生，测试逐键断言
除白名单外完全一致）。

> ⚠ 把 `start_terrain_obstacles` 和 `use_static_map` 同时设成 `false` 会选中
> `nav2_params.yaml`。该 profile 的两个 costmap 订阅不存在的 `/scan`，Nav2 会在**没有任何
> 真实障碍输入**的退化 costmap 上照常规划并输出控制量，不会报错。文件头有安全警告。

### 执行器链

`use_serial` / `mock_serial` 目前只影响日志与 `BridgeStatus`：`sentry_bridge` **没有实现
真串口 I/O**，`cmd_vel` 收下即丢弃。请求真串口（`use_serial:=true mock_serial:=false`）时
会每 5 s 打一条 ERROR 说明没有字节下发。

`cmd_vel_output_topic` 用于把正式输出隔离出去（旧 C 板验证时改到
`/validation/cmd_vel_big_yaw`），此时通常配合 `start_bridge:=false` 让隔离的桥独占串口。

### 速度链与 `safety_gate`

```
Nav2 → /cmd_vel_nav2_result → cmd_vel_adapter → /cmd_vel_gated
     → safety_gate → cmd_vel_output_topic（默认 /cmd_vel）→ sentry_bridge
```

`/cmd_vel_gated` 是**内部接线，刻意不做成参数**：若可配，就会有人把它配成等于
`cmd_vel_output_topic`，那样 adapter 的输出直达 bridge、门自己短路 —— 而门照样发布
状态、照样"在工作"，没人会发现。

门的位置在 `cmd_vel_adapter` **之后**是刻意的：adapter 是 `/cmd_spin` 的汇入点，门若
放在它之前，自旋注入的 `angular.z` 会绕过门。红线 4 不受影响 —— 门只做零/透传，
不做任何坐标旋转。

> **⚠ 默认配置下这道门会拒绝放行速度。** `gate_require_bridge` 默认 `true`，而
> `sentry_bridge` 当前无真串口、自报 `online=false / degraded=true`，于是门判 `unhealthy`
> 并持续输出零速。**这是有意的 fail-closed** —— 宁可不动，也不在"下发链路根本没接通"
> 时假装能动。真串口落地前若要在实车上放行速度，须显式
> `gate_require_bridge:=false`，并明白此时 bridge 状态不再参与许可。
>
> 仿真侧相反，默认 `false`：仿真链没有 `sentry_bridge`，要求它会让门永久拒绝。

### LIO 发散检测与 `~/reset_divergence`

`pose_adapter` 在每帧 LIO 位姿上做位姿合法性检查（时间戳/位置/四元数必须有限，四元数
模长必须在 `[0.9, 1.1]`）并跑三道可配置位置门（帧间速度 / 相对首帧 |z| / 离 LIO
原点距离）。任一检查触发即判发散，**停发 `/odom` 与两条动态 TF**，并把
`/localization/status` 降级；
`safety_gate` 消费该状态后拒绝放行速度，车停住。这是 fail-closed，不是故障。

绝对距离门不需要历史，**从启动或复位后的第一帧就生效**。相邻帧间隔
`dt < 1 ms` 时无法可靠计算速度：该帧按**非锁存丢帧**处理，不发 `/odom` / 动态
TF、不清除已累积的超速计数，也不更新位置/时间基线。重复戳若持续，
既有 `lio_timeout_s` 会在输入戳超时后将健康状态降级。

五个参数（`localization.launch.py` 声明，2026-08-12 起才有 launch 出口，此前只能改代码）：

| 参数 | 默认 | 含义 |
|---|---|---|
| `divergence_max_speed_mps` | `5.0` | 帧间位移速度上限，连续 `speed_hits` 帧超限才判定。`0` 关闭 |
| `divergence_speed_hits` | `2` | 连续多少帧超速才算数。1 帧易被野值误触发，2 帧代价 0.1 s |
| `divergence_max_abs_z_m` | `3.0` | 相对**首帧**的 \|z\| 上限。地面机器人。`0` 关闭 |
| `divergence_max_range_m` | `100.0` | 离 LIO 原点距离上限，首帧也检查，慢漂出兜底。`0` 关闭 |
| `divergence_latch` | `true` | 触发后是否锁存。置 `false` 会在位姿看似正常时报回 healthy |

三道门的**依据强度不一样**，调参前先读 `divergence_detector.hpp` 的类注释第 3 条：
速度门 `5.0` 的"不误触发"一侧与仿真无关且成立（Nav2 `vx_max: 1.5` 的 3.3 倍，实测健康
峰值 1.9 m/s）；但"发散一定被抓到"一侧只在仿真成立。**已知盲区**：帧间速度落在
1.9–5.0、同时 \|z−z₀\| < 3 m、\|p\| < 100 m 的**慢发散**，三道门全都不触发。

> **⚠ `~/reset_divergence` 是有陷阱的接口，别当成运行时恢复手段。**
>
> ```bash
> ros2 service call /pose_adapter/reset_divergence std_srvs/srv/Trigger
> ```
>
> 它**只清检测器的锁存**。锁存的立论是"ivox 地图已被错误位姿配准的点云污染"，而这个
> 服务**不重建地图、不恢复位姿可信度** —— 解锁只是把门重新打开，让可能仍然错误的位姿
> 重新流向 Nav2 和 costmap。
>
> 唯一正确的两种用法：
> 1. **已经重启了 Point-LIO**（地图确实是新的）；
> 2. **确认这次是误触发**（例如刻意做的隔离实验、或已核实位姿始终正确）。
>
> 若是真发散，正确做法是**重启定位**（`localization.launch.py`），不是解锁。
> 调用时节点会打 `WARN` 并在返回消息里复述原锁存原因，就是为了让这次操作留下痕迹。

**时钟回拨不解锁。** 回拨（重启 Gazebo、bag 重放）只丢掉旧纪元的位姿历史，锁存保留 ——
因为回拨并不重启 Point-LIO，地图没有因此变干净。代价是"上一轮锁过、只重启仿真不重启
定位"时新一轮仍然降级；此时诊断文本会明确写成
`lio divergence latch held across clock rewind; call ~/reset_divergence after restarting Point-LIO`，
且节点会打一条 `ERROR`。看到车不动先查这条，别去查"没收到里程计"。

仿真侧不需要额外调这个服务：`simulation_bringup` 每轮都会重起 `pose_adapter` 进程，
新进程本来就没有锁存。只有"Gazebo 单独重启、定位节点不重启"才会遇到跨回拨保留。

### 死参数：`use_odin`

`competition.launch.py` 里没有任何 `LaunchConfiguration("use_odin")`——它只被声明，从不
被读取。它是"Odin 不在默认依赖图里"这条契约的书面声明（`sentry_odin_overlay` 被
`COLCON_IGNORE` 排除，SDK 依赖封闭在该包内），**不是运行时开关**，传 `true` 不会有任何效果。

自己验证：

```bash
grep -c 'LaunchConfiguration("use_odin")' src/sentry_bringup/launch/competition.launch.py
# 期望输出 0
```

## 相关文档

- 现场操作流程：`docs/guide/README.md`
- 链路与 TF owner 事实：`docs/current/运行链路.md`
- 无实车验证：`src/sentry_simulation/README.md`
- 参数背后的架构取舍：`docs/DECISIONS.md`
