# sentry_simulation

Ignition Gazebo (Fortress / gz-sim 6) 仿真，用于在没有实车时验证导航链的
**感知几何、接线和 IMU 物理一致性**。

本项目运行配置只在根 `config/` 维护：模型/名义几何在 `robot/`，执行器与力控插件在
`control/simulation/`，桥接/DDS 在 `communication/`，出生位姿/合成点时间/旧启动延时在
`profiles/simulation_runtime.yaml`；Point-LIO 仿真只存六项差异，完整 YAML 由公共源生成。
包内完整 SDF/YAML 是工厂产物；首次升级实现正常构建。此后通过 `planned_simulation.launch.py` 或
`production_sim.launch.py` 正常启动，默认采用工作区根 tuning@5，也可传 `config:=FILE`；只改数据无需手工 generate/build/plan。
entry@4 冻结启动/模型/延时与预检预算，生产地图采用计划绑定世界；后续阶段不重读源 YAML。
旧 entry@1/@2/@3 只按冻结契约解释。`simulation_bringup.launch.py` 和 recording wrapper
保留安装工厂读取路径，其全部兼容选项不属于新的自动应用保证。
下方历史实验保留各自场景和证据边界，不是本轮性能复测。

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

`lidar_mount` 选择一对同名几何 preset：Gazebo 选对应 SDF，RSP 同时展开 URDF 的同名
preset。默认 `legacy` 保持老车历史行为；新哨兵必须显式选择 `inverted_520`。旧
`inverted_580` 仅是 2026-08-28 的历史粗估，不再是可展开或可启动的 preset。

| preset | SDF | mid360 相对 big_yaw | IMU 离地 | 证据边界 |
|---|---|---|---|---|
| `legacy`（默认） | `models/sentry/model.sdf` | `xyz="0 0.18 0.18" rpy="-1.013416985 0 0"` | 0.49690 m | 老车 URDF 推算，仍待机械实测 |
| `inverted_520` | `models/sentry_inverted/model.sdf` | `xyz="0 0 0.16" rpy="pi 0 -pi/2"` | 0.56412 m | 点云原点 O：SW 522.1 mm、带载尺量约 519 mm，取工作标称 520 mm；方向、水平偏置及随动关系仍待现场确认 |

两对安装链由 `test_sim_geometry_matches_urdf.py` 逐 preset 对照；两份完整 SDF 从同一根配置
模板生成。`test_sim_launch_contract.py` 同时锁住传感器 frame/topic、IMU truth、drive profile
替换、云台控制器和插件签名一致，不允许只手改其中一个生成模型。

上游 pb2025 的同名模型把 mid360 挂在 `gimbal_yaw` 上、legacy IMU 离地 0.3806 m。直接
沿用会让仿真的 odom 原点高度与本仓配置不匹配，仿真结论无法迁移到实车 —— 那正是原始
高度门 bug 逃过历次验证的同类盲区。

与上游的其他有意差异：基础物理使用 Ignition 自带的 `VelocityControl` /
`JointPositionController` / `OdometryPublisher` / `JointStatePublisher`；本包另自带
`LinkKinematicsPublisher` 和可选 `PlanarForceControl`，但不依赖上游
`rmoss_gz_plugins`。模型不包云台 pitch、装甲板、发射机构和灯条。

## 接口原则

仿真只负责把传感器数据送上 ROS 话题，**不启动定位与导航** —— 那两者复用实车 launch，
差异只允许出现在 `use_sim_time` 和 profile 选择上。话题名与实车一致：

| 话题 | 类型 | 说明 |
|---|---|---|
| `/livox/lidar/pointcloud` | `PointCloud2` | 与实车 `xfer_format=4` 的 PointCloud2 侧输出同名 |
| `/livox/imu` | `Imu` | 经 `sentry_sensor_pipeline` 规范化为 `/sensor/mid360/imu` |
| `/clock` | `Clock` | 所有节点以 `use_sim_time:=true` 运行 |
| `/sim/odometry_gt` | `Odometry` | **仅作对照真值**，不接入导航链。2026-08-05 起由 `OdometryPublisher` 提供——此前 `MecanumDrive` 的同名话题只 advertise 从不发消息，该话题一直是空的 |
| `/sim/imu_link_gt` | `Odometry` | `mid360_imu` 后求解位姿/速度，**仅供 `verify_imu_consistency`**；bridge 为 lazy，不进定位与导航 |
| `/cmd_vel_sim` | `Twist` | `cmd_vel_adapter` 输出（`big_yaw_link` 系），供 executor 消费 |
| `/cmd_vel_chassis_sim` | `Twist` | `sim_chassis_executor` 输出（chassis 系），桥给 Gazebo |
| `/sim/gimbal_yaw_cmd` | `Float64` | 云台目标角；诊断时由 `verify_gimbal_decoupling` 发布 |

真值 odom 刻意不占用 `/odom`：否则导航链就绕过了 Point-LIO → pose_adapter 这条被验证
对象，仿真变成自证。

### 仿真点云时间语义

Ignition `gpu_lidar` 发的是某个离散仿真时刻的规则网格快照，原始 `header.stamp` 在本机
实测到达年龄中位数/P95 为 `8/9 ms`；它不是一帧 100 ms 扫描的开始时刻。它没有逐点时间，
所以 `sim_cloud_adapter` 仍要补一个严格递增的正 `time` 字段，避免 Point-LIO 的 VELO16
分支错误退回机械雷达 yaw 推断。

Point-LIO 会把 `cloud.header.stamp + max(point.time)` 当作 lidar 末端时刻，并据此给
`/aft_mapped_to_init` 打戳；`pose_adapter` 再原样沿用该戳。因此默认
`sim_point_time_span_s:=0.000001`：`1 us` 只用于选中正确的解析路径，不声称模拟真实
Mid360 扫描。历史默认的 `0.1 s` 会把 LIO 输出人为推到快照之后一帧，不能再作为正常配置。

完整链路运行 `verify_timestamp_alignment` 会同时检查云头戳保留、Point-LIO 的末端戳闭合、
`pose_adapter` 未重打戳，以及固定基线下的真值轨迹残差。短步进的轨迹最优点不是独立的
延迟测量：只有非零时移超过 `50 ms` 且能使零时移残差至少下降一半，才会判为实质性错位。
它明确区分 header 所代表的测量时刻和约 `45 至 51 ms` 的本机计算到达延迟；后者不是通过
伪造未来 header 解决的问题。

这仅是此 Ignition 快照模型的时间语义修正。真实 Mid360 的逐点扫描时间、去畸变行为、
网络/驱动延迟及实车定位精度仍不在仿真结论范围内。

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

完整启动、分终端调试、录制会话、零残留门禁和所有判据命令只维护在
`docs/guide/01-仿真验证.md`；本文只记录包的设计与证据，避免命令副本漂移。

本机出现输入点云/IMU 持续发布而 Point-LIO 不初始化时，可显式选用
根 `config/communication/dds/fastdds_udp_loopback.xml`（安装仍为本包 config 同名文件）排查 Fast DDS 共享内存传输路径。它仅允许回环 UDP，
需同时设 `ROS_LOCALHOST_ONLY=0`，否则 Humble 的 localhost-only 设置会补回共享内存传输。
配置不默认加载，不适用于与实车跨机通信；具体环境与恢复步骤见上述指南。
录制管理器的只读 ROS 查询在 TERM 后最多再等 2 秒便强制退出；节点查询失败不能当作零残留。

全链入口是 `simulation_bringup.launch.py`。它把 `lidar_mount` 同时传给 Gazebo SDF 与
RSP URDF；独立 `sisyphus_bringup.launch.py` 也支持该参数，但只在其内部 RSP 开启时生效。
默认 `drive_profile=force`；`velocity` 只用于历史兼容/非物理负例。调试 `inverted_520` 时，
分开的 Gazebo 与 RSP 入口必须选择同一 preset，否则运行时会破坏 SDF/URDF 几何契约。

通用清场会精确识别本仓会话 rosbag，先 SIGINT flush，再清仿真进程；正式录制会话仍应由
`run_with_recording.sh stop` 收尾，因为只有它会做必要话题后置检查、摘要和状态清理。
完整步骤见上述 guide。

## 高度门判据

运行入口为 `verify_height_gate`（完整命令见 guide）。退出码 0 = 障碍点穿过了高度门与
intensity 门。实测的 A/B 结果（Ignition Fortress
6.16，`height_gate_test` 世界）：

| `loam_interface` 前缀 | terrain 点数 | z 范围 | 地面 z | 窗 `[0, 2]` 内 |
|---|---|---|---|---|
| 单位变换（修复前） | 217 | −0.734 … −0.004 | −0.685 | **0（0.0%）** |
| 落地平移 +0.4969（修复后） | 1862 | −0.120 … 0.637 | −0.027 | **571（30.7%）** |

修复前**没有任何**障碍点通过高度门，而节点全在跑、路径照样规划 —— 这就是为什么
频率级/存在性级检查抓不到它。

取帧策略（2026-08-28 修）：与几何真值判据统一为"等首帧后再收 5 s、取点数最多的一帧"。
旧行为取第一帧，而 `/terrain_map` 帧点数会在几十到几百之间横跳（2026-08-04 实测抓到
6 个点的帧，p05 地面高度由 2~3 个点决定、假红）。修复后连续 3 次取到 2336–2406 点
的稠密帧。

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

## 几何真值判据

运行入口为 `verify_terrain_geometry`（完整命令见 guide）。`verify_height_gate` 只验 z 方向的标量（地面高度、窗内占比、intensity 门），一个绕 x 轴
的整体旋转仍可能让它通过——只要还有足够的点落进 `[0, 2]` 这个很宽的窗。这条补上缺的
自由度，期望值全部由 `worlds/height_gate_test.sdf` 与 URDF 推导，**不含任何人工标定值**：

| # | 判据 | 覆盖 | 期望值 |
|---|---|---|---|
| 1 | 地面拟合平面的法向与 z 轴夹角 | roll / pitch | 0°（门限 1.5°） |
| 2 | 该平面在机器人正下方的高度 | 落地平移 | 0 m（门限 ±0.08） |
| 3a | 至少两个地标箱在其 SDF footprint 内达到点数 | 地标位置 | 每箱 ≥ 8，地标 ≥ 2 |
| 3b | 障碍点落在已知箱体或房间墙 footprint 内的比例 | yaw 与 xy 尺度 | 1.00（门限 0.85） |
| 4 | 机器人周围 `r ∈ [0.6, 1.5]` 空地板上的障碍点 | 伪障碍 | 0（门限 5） |

odom 与世界坐标的换算是闭式的，不是拟合出来的：脚本在选中点云帧时同步快照
`/sim/odometry_gt` 与 `/odom`，由同一刚体的两套二维位姿求出 `T_odom_world`，再把 terrain
点反变换到 SDF 世界系。机器人周围地面拟合半径和空旷环带则始终以当前 `/odom` 位姿为
中心。因此判据既能在 spawn 点运行，也能在停车后的移动位置运行。

### 基线实测分布（8 次采样，Ignition Fortress 6.16，`height_gate_test`）

| 量 | 实测范围 | 门限 |
|---|---|---|
| 地面倾角 | 0.008 … 0.082° | 1.5° |
| 机器人处地面 z | +0.0028 … +0.0062 m | ±0.08 m |
| 地面点数 | 1014 … 1085 | ≥ 100 |
| 拟合残差 rms | 0.0195 … 0.0215 m | （仅诊断） |
| `obstacle_low` / `mid` / `tall` 点数 | 15–31 / 18–22 / 32–39 | ≥ 8 |
| footprint 纯度 | **1.000（8 次全部）** | ≥ 0.85 |
| 空地板伪障碍 | **0（8 次全部）** | ≤ 5 |

出生点纯度恒为 1.000；车辆移动后，进入 terrain 局部范围的房间墙也计入已知几何。实测
先导航到世界 `(2.964, 0.123)` 再运行：动态 `T_odom_world` 的 yaw 为 `+0.007°`，两个可见
地标分别 21/18 点、东墙点全部正确归类，纯度 `73/73=1.000`，判据通过。远处地标允许因
局部衰减或遮挡不可见，但至少两个空间分离的地标必须达到点数门限。

### A/B：坏配置下这条判据确实变红，且诊断互不混淆

只改 `loam_interface` 的 `lidar_frame` 一行，其余参数逐字相同（对照组用未改动的副本
跑同一条 launch 路径，确认 harness 本身中性）：

| `lidar_frame` | 地面倾角 | 机器人处地面 z | 纯度 | 空地板伪障碍 | 退出码 |
|---|---|---|---|---|---|
| `mid360_imu_level_frame`（对） | 0.058° | +0.0058 | 1.000 | 0 | **0** |
| `mid360_imu_ground_frame`（前缀退化为单位变换） | 0.052° | **−0.4915** | 1.000 | 0 | **1** |
| `mid360_imu_frame`（带 roll −58.0645°） | **27.29°** | −0.4011 | **0.145** | **70** | **1** |

两点值得记住：

1. **单位变换那一支只有判据 2 报红**，倾角、障碍点数、纯度全绿。因为纯 z 平移不改变
   `terrain_analysis` 的"离地高度"语义，箱子照样认得出来——这正是当初它能骗过所有
   存在性检查、只被 costmap 的绝对 z 门拦住的原因。
2. **倾斜那一支拟出来的是 27.29°，不是 58°。** `terrain_analysis` 会重新估计局部地面，
   点云整体倾斜后只剩一个畸变子集被判为地面（拟合残差 rms 从 0.020 涨到 0.297，地面点
   从 ~1050 掉到 ~200，障碍点从 ~80 涨到 ~248）。判据仍然红得干净，但不要把这个数字
   当成安装倾角的测量值。



仿真第一次跑通就暴露了一个此前静态审查没发现、且**同样影响实车**的配置错误：

`ObstaclesCritic.consider_footprint: true` 要求 costmap 提供 polygon footprint，而四个
profile 的 costmap 都用 `robot_radius`。不匹配会让 `controller_server` 在 activate 阶段抛
`Considering footprint in collision checking but no robot footprint provided in the costmap`，
`lifecycle_manager` 随即 abort 整个 bringup —— 现象是"节点都起来了但全都不 active"，很容易
误判成 TF 或时间同步问题。上游 pb2025 同样用 `robot_radius` 且不设此项（默认 false）。
已在四个 profile 统一改为 `false` 并加回归测试。

## 控制闭环（2026-08-07 重新稳定通过）

导航闭环**没有独立的"反馈话题"**，环是通过物理世界闭合的：

```
Nav2 规划 -> /cmd_vel_nav2_result -> cmd_vel_adapter -> /cmd_vel_sim
  -> sim_chassis_executor -> /cmd_vel_chassis_sim
  -> Gazebo drive profile 底盘运动 -> 雷达/IMU 观测到自身运动
  -> Point-LIO -> pose_adapter -> /odom + TF -> Nav2 下一周期读到新位姿
```

车不动则 LIO 永远观测到静止、Nav2 永远读到同一位姿，环是断的。

执行器更换后曾稳定走弯路：全局路径约 3 m，但车走 8.85 m、终点误差 1.52 m。根因不是
执行器或 LIO，而是 MPPI critic 激活区间存在吸引力死区：`GoalCritic` 仅在距目标 0.5 m
内启用，`PathFollowCritic` 在 1.5 m 内停用，0.5–1.5 m 内没有任何吸引控制量靠近目标的
critic。四个 profile 统一将 `GoalCritic.threshold_to_consider` 改为 1.5，并用测试锁定
`GoalCritic >= PathFollowCritic`。

三个独立的“清理 -> 启动 -> 导航 -> 清理”运行都成功，终点误差
`0.073 / 0.110 / 0.078 m`，Gazebo 真值路程 `3.020 / 3.001 / 3.012 m`，action 均为
`STATUS_SUCCEEDED`。2026-08-07 最终移动地形联测的第四次运行也通过：

```
start (-0.012, -0.156) -> goal (3.00, 0.00)
final (2.928, -0.088)  距目标 0.114 m (容差 0.35)
Gazebo 真值路程 2.993 m，action status 4 (SUCCEEDED)
PASS: 车被指令驱动、走到了目标、且全程避开障碍
```

### 打通过程中修掉的六个真实缺陷

全部属于"SDF 校验 Valid、插件正常、话题有发布者，但车不动"的高误导性故障：

| 缺陷 | 症状 | 修法 |
|---|---|---|
| bringup 没启动 `cmd_vel_adapter` | 速度停在 `/cmd_vel_nav2_result`，环断开 | 补启动（复用实车节点） |
| `robot_state_publisher` 起得太晚 | 两个 adapter 卡在 `big_yaw_link does not exist`，cmd_vel **501 条全为零** | RSP 移到最先启动 |
| 缺 `base_to_chassis` fixed joint | 整车自由落体到 z ≈ −19000 m | 补该 joint |
| 底盘命令桥错话题 | 车不动 | `VelocityControl` 挂 model 时命令话题为 `/model/<name>/cmd_vel` |
| chassis 碰撞体贴地 | 底盘坐地、轮子不承重、无牵引 | 碰撞体压矮上抬 |
| `chassis_to_big_yaw` 写成 revolute **而无驱动** | 云台变自由摆，向 TF 注入 32.9° 假 yaw，车原地打转 | 加 `JointPositionController`，或退回 fixed |

### 底盘执行器 profile

原先用 Ignition 自带 `MecanumDrive`，车**只能沿固定朝向直进/直退**——横移实测净位移
仅 0.0001 m。13 次探针实验确认这不是参数问题：

- 圆柱轮在 `-,+,+,-` 模式下四轮纵向力互相抵消，产生不了侧向推力
- 各向异性摩擦（`fdir1` 45° X 型 + `mu/mu2` 拉开）确实生效（把 `fdir1` 设成滚动方向、
  `mu=0.001`，前进位移降到 9.6%），方向学也正确（翻转布局 `dy` 严格反号），但横移是
  **低频极限环振荡**：路程 4.43 m 而净位移仅 0.093 m
- 加 `WheelSlip` 的 slip compliance 无改善；柔度从 1.0 调到 0.1 结果几乎不变、低速
  (0.15 m/s) 同样振荡 —— **参数不敏感说明问题在结构**：缺的是滚子那个运动学自由度，
  不是摩擦的方向性；且圆柱是线接触，接触线各点滑移方向不同，单一 `fdir1` 描述不了
- 上游 `MecanumDrive2` 能横移，是因为它读 chassis 实际速度做 PID、用 `AddWorldWrench`
  直接给底盘施力，**完全绕过轮子**（其 `PostUpdate` 里"检查轮子是否触地"至今是 TODO），
  且它的 `wheel_*.dae` 只用于 visual、碰撞体同样是圆柱 —— 不是几何更真，是物理更假

改用 `VelocityControl` 后实测：速度精确（6s×0.5 → 2.988 m，0.4% 误差）、**碰撞仍然生效**
（撞墙停在 x=2.680 ≈ 墙 3.0 − 墙半厚 0.1 − 车半长 0.21，此后 240 个采样点纹丝不动）、
无惯性、按 model 局部系（= 底盘系）解释速度。

**取舍**：放弃轮地动力学与加减速特性。按本仓边界（执行器边界到 `sentry_bridge` 为止，
底盘控制归电控）这是语义正确而非妥协，但意味着**仿真的路径跟踪精度优于实车**，
不能用来判断实车跟踪性能或标定 MPPI 的加减速参数。四个轮子保留，只作视觉与支撑。

`VelocityControl` 还有一个独立的传感器问题：它在每个 1 ms 物理步直接赋速，
接触/摩擦约束再把速度拉回；Ignition IMU 会把这个步内差值当成加速度。因此它
可以保持位移和碰撞几何正确，同时给出与后求解轨迹不一致的 IMU。

2026-08-15 增加独立判据：`LinkKinematicsPublisher` 只读 `mid360_imu` link 的后求解
位姿和局部速度，以 1 kHz 相邻速度反算 `f = Rᵀ(a-g)`；它不读 IMU system 的
加速度，因而不是自证。同一个新启动的 `height_gate_test` 世界、同一组五工况结果：

| profile | 静止 med/P95 | 云台摆动 | 直行 | 自转 | 顶住障碍 | 结果 |
|---|---:|---:|---:|---:|---:|---|
| `velocity` | 0.000/0.000 | 0.014/0.064 | 0.002/0.002 | **2.094/2.463** | **388.840/479.924** | FAIL |
| `force` | 0.000/0.000 | 0.001/0.010 | 0.000/0.000 | 0.000/0.000 | 0.000/0.000 | PASS |

数值是加速度向量误差的中位数/P95，单位 m/s²；每段 372–632 对样本。这轮受控实验
没有复现旧记录中“正常直行恒定 5.89 m/s²”，所以不再把“污染是所有平移的常态”
当作当前事实；本轮严格证明的范围是自转和持续接触。

`force` 使用同一 `/model/sentry/cmd_vel` 和底盘局部速度语义，但读后求解速度、
以限幅 P 力/力矩经 `AddWorldWrench` 施加。限幅仍为 x/y `100/200 N`、yaw
`100 N·m`。为克服当前圆柱支撑轮缺少麦轮滚子自由度引入的伪侧向阻力，
y 轴 P 增益为 3000；这不是实车 PID 标定值。最终参数下 `verify_motion_chain` 也通过：
`vx/vy/斜向` 真值位移分别为 `0.599/0.521/0.547 m`，斜向横偏 `0.046 m`，LIO/TF 与真值一致。

运行判据时两个终端必须使用相同 `ROS_DOMAIN_ID` 和 `IGN_PARTITION`；force/velocity
对照的完整命令见 guide。自 `9174289` 起 `force` 是 `simulation_bringup.launch.py` 和
IMU consistency bringup 的默认值：它已通过
IMU 五工况、三方向运动链、30° 非零云台解耦、完整 Nav2 闭环和 4 圈长时程 Point-LIO
回归。后者完成 8/8 个航点、持续 62.8 s，
最大真值误差 0.127 m、误差斜率 −0.0072 m/min、LIO/真值路程尺度 1.004。`velocity`
只保留为显式历史兼容/非物理负例（上方对照组把它改成 `drive_profile:=velocity` 即得
预期 FAIL），不是因为 `force` 未通过这些仿真判据；`force` 的高 y
轴增益仍是当前圆柱支撑轮模型的补偿，且两种 profile 都不能代替实车控制或 IMU 标定。

### 速度链多了一级：sim_chassis_executor

```
cmd_vel_adapter -> /cmd_vel_sim (big_yaw_link 系)    ← 第一级旋转，本仓代码，被测对象
  -> sim_chassis_executor（读云台关节真值做第二级旋转，模拟电控）
  -> /cmd_vel_chassis_sim (chassis 系) -> 所选 drive profile
```

两级串起来 `v_C = R(φ)·R(θ)ᵀ·v_F`；底盘朝向恒定且启动时云台与底盘对齐时 θ = φ，于是
**车的世界系运动方向应与云台角无关**。若 `cmd_vel_adapter` 把 `R(θ)ᵀ` 写成 `R(θ)`，
则云台转 30° 车偏 60°。这是 `cmd_vel_adapter` 非零 yaw 路径唯一的端到端判据来源。

⚠ executor 必须读 `/sim/joint_states`（Gazebo 关节真值），**不能**读
`fake_yaw_base -> big_yaw_link` 的 TF —— 那是 pose_adapter 从 LIO 推算的 θ，正是被检验的
对象，用它做第二级会让判据自证。也**不能**把关节状态桥到 `/joint_states`（无 `/sim`
前缀），否则 RSP 会发布 `fake_yaw_base -> big_yaw_link`，与 pose_adapter 双 owner。
以上三条各有测试钉住并做过 A/B。

### 诊断入口与故障注入（2026-08-07）

- `motion_probe_bringup.launch.py` + `verify_motion_chain` 绕过 Nav2，分别注入纯 `vx`、纯
  `vy`、斜向速度，并同时对照 executor、Gazebo 真值、LIO `/odom` 和 TF。三方向均通过，
  证明速度链方向/尺度一致，也把上述弯路问题收敛到 Nav2 输出之前。
- `fault_injection_bringup.launch.py` + `verify_fault_injection` 使用隔离的 `/fault/*` 话题，
  由判据独占 `/clock`。它已覆盖非零 30° 速度旋转、命令断流归零、时钟回拨清缓存、
  health 降级及新时间纪元恢复。
- `gimbal_probe_bringup.launch.py` + `verify_gimbal_decoupling` 驱动真实 Ignition 云台关节到
  30°，验证关节与 TF 相差 0.24°、两级速度旋转抵消、Gazebo 沿固定世界 +x 运动、命令
  超时后话题与物理车均停车。

历史 `velocity` profile 的三次非零云台运行曾出现 Gazebo 真值约 `0.8 m`、LIO `/odom`
位移比例 `1.59× / 2.58× / 43.94×` 的不稳定结果，因此当时判据只把方向作为强断言。
**根因已于 2026-08-08 定位并修复**（`4bb41ba`）：仿真 profile 的 `acc_norm` 原为 1.0
（按 g 解释），而 Ignition IMU 输出 m/s²，加速度被放大 9.81 倍。修复后尺度升级为硬
判据（[0.85, 1.15]）；2026-08-28 复测 velocity 三次 `1.001/0.999/0.998`、force
`0.993`，两 profile 无差异——该残留被 acc_norm 完全解释，不是执行器特有问题。
这只证明单个 30° 角的仿真链路正确，不能据此宣称已验证全云台角域的 Point-LIO 精度
或实车精度。

### 运动学限制的当前状态（2026-08-28 更新）

MPPI 的 `wz_max` 是 0（Humble 按 ±wz_max 对称限幅）—— V1 里底盘转向不归 Nav2、由 `/cmd_spin` 独立拥有。

- **小陀螺已可验**：`verify_spin_nav` 以 20 Hz 发布 `/cmd_spin`（判据代发刺激源，
  与云台判据代发 `/sim/gimbal_yaw_cmd` 同模式），底盘自旋 + 导航复合工况已有基线
  （见下方小陀螺判据一节）。更高速率/更长时间工况用 `spin_rate` 参数扩展。
- **常驻 `/cmd_spin` 发布者仍缺**：手动注入命令与前提条件（Nav2 输入必须新鲜，
  否则 adapter 全零连 angular.z 也不转发）见 `docs/guide/01-仿真验证.md`
  "手动注入小陀螺 / 云台"一节。
- **云台指令常驻发布者仍未实现**：`/sim/gimbal_yaw_cmd` 仍由判据代发，无连续扫掠工况。

所以车默认朝向固定，但可以向任意方向平移（斜向目标实测可达）；自旋态由判据按需注入。

### 小陀螺判据（2026-08-28 新增）

运行入口为 `verify_spin_nav`，前提和完整命令见 guide。底盘按 2.0 rad/s 持续自旋的同时发
3 m 导航目标，四组断言：真值平均角速度 ≈ 命令值
（排除 `/cmd_spin` 没到底盘）、executor angular.z ≈ 命令值（排除链路中段丢失）、
到达目标（自旋下两级旋转恒等式 v_C = R(−ψ)·v_F 的端到端断言，符号错会原地画圈）、
LIO 位移与真值偏差 ≤ 0.50 m（Point-LIO 在持续旋转下的核心压力项）。

三次独立基线（force profile）：角速度 1.955 rad/s（误差 2.2%）、全程 ≈1.60 圈、
到点 0.102/0.111/0.124 m、**LIO/真值偏差 0.046/0.049/0.056 m**。

边界：仿真里云台随底盘转（无对敌保持），传感器经历持续旋转，比实车更严；
2.0 rad/s 是首个数据点不是全速域代表值；仿真时钟预算（自旋下实测 RTF 可跌到 ~0.1×，
wall 预算会假超时，脚本内部已用仿真时钟）。

### 绕障判据（2026-08-08 落地，此处补记）

`verify_obstacle_avoidance`：目标正后方挡障碍，四条判据各堵一种假通过
（撞停/直穿/贴蹭/终点凑巧偏移）。实测绕行 0.758 m、净空 0.738 m、
路程 4.437 vs 直线 4.000。使用说明见 `docs/guide/01-仿真验证.md` 判据四。

2026-10-01 起，`verify_nav_loop`/`verify_obstacle_avoidance`/`verify_spin_nav` 的"没撞"改为
**真值车体外包到世界箱体的采样间隙与线性插值下界**（`footprint_clearance.py`，须 > 0），
替代车心到障碍中心距离（0.40/0.30 阈值只抓得到迎面撞，侧擦/擦角/长墙都漏）。
下界只约束首末样本之间的线性位置/匀速转角插值，不能证明未观测的真实物理轨迹无碰撞。
真值缺失、断流、测量戳非有限/不严格递增或样本间隔 > 0.2 s 时 nav_loop/obstacle 退出码为 2
（试验无效），不再 WARN 后 PASS。spin 使用测量戳检查覆盖，并保留初始世界朝向绘制外包。
上面 0.738 m 是旧口径的车心距，不是包络间隙。

### 其余健壮性/一致性判据

`verify_safety_gate`（两个独立启动，分别验证健康放行与启动即缺 bridge 时不运动）、
`verify_safety_gate_transition`（同一会话先运动、再桥健康故障、实际停止并恢复）、
`verify_long_run_drift`（4 圈 8 航点 62.8 s，最大误差 0.127 m、斜率
−0.0072 m/min）、`verify_timestamp_alignment`（云头戳/末端戳闭合与真值残差）。
用法与基线见 `docs/guide/01-仿真验证.md` "安全与一致性判据"一节。

仿真入口显式透传 `robot_radius` 和 `legacy_nav_validation`。后者同时限制 MPPI 和末级门，
末级平移模长为 0.35 m/s，自旋为 0。过程判据需要此配置及 `gate_require_bridge=true`，
在独立本机仿真域提供合成桥健康源，分别支持断流与不健康注入；保存原始时序、归零延迟和真值停止路程。
合成桥状态不构成串口验证，Gazebo 的停止路程也不是实车舵轮标定。

## 已知限制

- 仿真的 `gpu_lidar` 出的是规则网格点云，没有 Livox 的非重复扫描图样，也没有逐点
  时间戳。`sim_cloud_adapter` 只补 `1 us` 的伪逐点时间来选择 Point-LIO 的正确解析路径，
  不复现扫描图样；Point-LIO 在实车订阅 `/sensor/mid360/lidar` 的 `CustomMsg` 以保留逐点时间，
  仿真只能喂 `PointCloud2`（`lidar_type: 2`，走 `velodyne_handler`）。
- 该分支没有 MID360 tag 字段，**tag 筛选（strict/legacy）不适用**，tag=0x20 删真点、tag=0 鬼影
  这类效应不能用仿真验证。自车过滤 2026-10-01 起在该分支与 CustomMsg 路径同一判定
  （`self_filter_test` 钉住两路删点一致），`simulation_bringup`/`run_with_recording.sh start
  --mid360-self-filter` 透传 `chassis_520(_near)`；仿真能验它的**几何删除**（圈内低物/细杆被删、
  体素回落），不能验实车近场光学（混合回波、罩体挡光、鬼影统计）。
- 仿真车体仍是 0.42×0.30 旧底盘（外包 0.44×0.36），不是实车 520×500；雷达 52° 下沿看不到车身，
  仿真近场比实车干净。接触判据用 `sentry_simulation/footprint_clearance.py` 的仿真外包。
- 仿真不启动 map_server，Nav2 选 `nav2_params_simulation.yaml`（全局 rolling、无 static_layer、
  `footprint_clearing_enabled: true`、`allow_unknown: true`）；实车 first-trial 是 terrain_static
  （静态图、footprint clearing 关闭、`allow_unknown: false`、`inflate_around_unknown`）。仿真闭环通过
  不覆盖“车心格被占后卡死”或未知格策略这类 terrain_static 行为。
- 因此仿真**不能**用于验证与逐点去畸变、扫描图样相关的行为（高速运动下的畸变补偿、
  稀疏扫描下的特征提取稳定性）。它验的是几何与接线，不是 LIO 精度。
- IMU 无随机噪声/偏置模型。`force` 通过的是“理想 IMU 与理想刚体运动一致”，
  不是实车噪声、振动或标定误差验证；不能据此判断实车定位精度。`velocity` profile
  在自转/持续接触时另有已证的伪加速度，更不能用于 IMU/LIO 数值保真结论。

## 生产配置等价软件集成

`production_sim.launch.py` 是独立的本机入口，要求专用 ROS domain、Ignition partition 和新的
`output_dir`。它固定倒装安装、near、名义 520×500 碰撞箱、0.2 s 命令超时、首轮限速与启动保持。
定位静止基线建立后，fixture 将世界碰撞箱转换到初始 odom/map 系生成先验地图，使用
terrain_static 启动同一 Nav2；运行中不把真值送入定位或 TF。

速度经过真实 sentry_bridge、自动分配的 PTY 和 CRC 校验后的 A1，再进入仿真执行器。
仿真 peer 只回 B3 心跳，不伪造可用于真实闭环的 B4 测量。力控插件有 0.2 s 墙钟命令 watchdog。
fixture 退出会结束所拥有的仿真；本机清理器仅识别带会话身份的 PTY bridge。
固定计划的 bridge 使用参数 YAML，清理器通过同会话 `bridge_attempt/receipt.json` 的
PID/启动时间、boot/domain/RMW、原 `pty_bound` bundle 与实际 argv 核验身份；旧显式 PTY
参数仍兼容。launcher 丢失或 PTY 已关闭不妨碍核验。身份缺失/漂移时拒绝发送信号，
同时拒绝“已清空”结论；不得扩大为按进程名清理真实串口或其它会话。

普通 simulation_bringup 默认仍为原滚动地图与旧模型；上文历史几何/性能数据不自动适用于
新入口。新入口、测试步骤和当前结果分别见本地 docs/guide/21 与 HANDOFF。
可选回环 UDP 配置的发送/接收缓冲区为 8 MiB，避免大型点云分片溢出；没有修改系统 sysctl。

时间戳检查现在保留超限候选、未配对、重复/复用及覆盖统计。无法建立可靠配对时拒绝通过；
仅凭 header 无法证明所有整周期别名的消息身份，仍需运动时移检查与充分观测。
运动、云台、安全门和 IMU 探针按明确单调时钟期限发送，回调就绪不会提升命令频率。

固定计划入口：`planned_simulation.launch.py` 消费普通仿真的业务节点计划，物理资源仍由
登记的 gazebo owner 负责；`production_sim.launch.py` 先产生无 PTY/地图副作用的模板，
fixture 分配 PTY 和完成原静止基线后分别创建子 bundle，再启动 bridge/navigation 阶段。
旧 bundle 不被原地修改，限速/时钟/超时/接线不能混入绑定；启动保持不自动解除。
P3a 中普通仿真可消费经 `--installed --config` 编译的完整计划；production_sim 的可选 launch
参数 `config` 只用于首次模板编译（空值保留工厂默认）。完整策略与 initial 阶段检查先于 fixture
创建，PTY/地图子阶段只继承固定输入，不重新解析配置。tuning@2/@3/@4 的兼容与原登记
Nav2/terrain/LIO 白名单见根 config README；不是任意原生文件或计数类字段开放。
阶段 receipt 与参数证据分别关联，软件参数通过不代表实车运动/制动或长期稳定性。
