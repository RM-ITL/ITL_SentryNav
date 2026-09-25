# competition.launch.py 参数权威表

本文是 `sentry_bringup/launch/competition.launch.py` 全部 launch 参数的**唯一权威出处**。
其他文档（`docs/guide/`、包 README、learning 章节）引用本文，不复制参数表。

> **下面「参数总表」的表格由 `test/launch_args_doc_test.py` 锁定**：参数名、默认值必须与
> `competition.launch.py` 逐条一致，少一个、多一个、默认值不符都会让测试失败。
> 改 launch 默认值必须同步改这张表。表格格式（`| \`名字\` | \`默认值\` | 说明 |`）不要改。

最近核实：2026-09-13
核实方式：定向构建后运行 `python3 -m pytest` 的 launch 契约、地图校验和 bridge 静态测试

## 最短用法

默认值已全部收敛到安全侧，**不带任何参数即可启动**：

```bash
ros2 launch sentry_bringup competition.launch.py
```

NUC 默认不启动本机 RViz；操作手电脑需要显示时用 `./nav.sh local-rviz true` 起。

## 参数总表

| 参数 | 默认值 | 说明 |
|---|---|---|
| `world` | `full_test_20260719` | 地图 stem，对应 `sentry_localization/maps/<mode>/<world>.yaml`。**必须真实存在**，否则 fail-fast。`slam:=true` 时不生效 |
| `mode` | `reality` | 地图子目录，`reality` 或 `simulation` |
| `slam` | `false` | `true` 切到二维栅格建图链，不启动 Nav2 控制与 bridge |
| `use_static_map` | `true` | 启动独立 `map_server`；**任何情况下都不启动 AMCL** |
| `use_serial` | `false` | 是否请求真实串口；实车显式使用 `use_serial:=true mock_serial:=false` |
| `mock_serial` | `true` | bridge 以 mock 模式运行；mock 永远不代表真实电控健康 |
| `device_name` | `/dev/gimbal` | 电控 USB CDC 设备路径；实车使用 udev 软链，不依赖 `/dev/ttyACM0` |
| `baudrate` | `115200` | 串口配置值；CDC 通常忽略，但 pty/USB-TTL 路径仍校验支持的速率 |
| `status_rate_hz` | `20.0` | bridge 状态发布频率 |
| `gimbal_rate_hz` | `100.0` | mock 云台状态发布频率 |
| `chassis_tx_rate_hz` | `50.0` | `0xA1 ChassisCmd` 下行频率 |
| `gimbal_tx_rate_hz` | `100.0` | `0xA2 GimbalCmd` 下行频率 |
| `decision_tx_rate_hz` | `20.0` | `0xA3 DecisionCmd` 下行频率；无决策时仍持续发 false/false |
| `cmd_vel_timeout_s` | `0.2` | 底盘命令超时后发送零速帧 |
| `gimbal_cmd_timeout_s` | `0.2` | 云台命令超时后停用/停火并保持最后有限角度 |
| `decision_timeout_s` | `0.5` | permit 话题超时后回到 `decision_default_permit` |
| `uplink_timeout_s` | `0.5` | 有效版本匹配的 B3 心跳超时后 bridge degraded |
| `shoot_state_timeout_s` | `0.5` | B2 弹速/发射状态缓存过期预算；只影响自瞄状态可用性诊断，不影响导航健康门 |
| `decision_default_permit` | `false` | 无决策或 permit 过期时的 fail-closed 默认值 |
| `publish_gimbal_frame_feedback` | `true` | 是否发布 B4 反变换诊断话题，不进入实时控制链 |
| `start_bridge` | `true` | 是否启动 wire v3 `sentry_bridge`。仅隔离 bench/legacy 串口 owner 时才设 `false` |
| `cmd_vel_output_topic` | `/cmd_vel` | **`safety_gate` 的输出**话题（`big_yaw_link` 语义）；`sentry_bridge` 订阅它 |
| `enable_safety_gate` | `true` | `false` 时跳过健康许可，仅用于对照实验；命令新鲜度、有限性与末级速度上限仍生效 |
| `startup_inhibit` | `false` | 新车首轮入口预检期间保持末级零速；只有预检通过后解除，原有健康、地形、限速门继续生效 |
| `gate_require_bridge` | `true` | 是否要求 `BridgeStatus` 参与速度许可。**默认 true 会导致门拒绝放行**，见下 |
| `gate_require_terrain_status` | `false` | A 批严格地形门：`terrain_map_status`/`terrain_map_ext_status` 未配对、地面失效或输出暂停时关闭速度许可。默认 shadow（false）仅观察；启用前须完成 A2/A3 联合验收 |
| `terrain_validity_mode` | `legacy` | A 批有效期模式：`legacy` 保持当前生产链；`strict` 原子启用地面有效性、消费时有效期和最终许可门。完成 A3 与部署验收前保持 `legacy` |
| `obstacle_cloud_mode` | `legacy` | B 障碍细云模式：`legacy` 使用旧输入；`shadow` 只旁路比较；`filtered` 送入正式 terrain 链。完成 B/C/D 前保持 `legacy` |
| `obstacle_support_mode` | `off` | C 支持策略：`off`、`representative`（C1）、`spatial`（C2）、`temporal`（C3）。`filtered` 不允许与 `off` 组合；当前生产默认保持 `off` |
| `legacy_nav_validation` | `false` | MPPI 的 vx/vy 各 0.35 m/s，末级平移模长 0.35 m/s、禁止自旋、XY 容差 0.10 m；不切换 wire v3 |
| `use_odin` | `false` | 兼容参数；为 true 时仅提示使用 sentry_odin_overlay，不启动副链 |
| `start_livox_driver` | `true` | 启动实体 Livox 驱动；仅离线回放/隔离 smoke 关闭，pipeline 输入校验保持启用 |
| `use_rviz` | `false` | 是否启动本机 RViz；操作手电脑使用 `./nav.sh local-rviz true` |
| `localization_mode` | `lio_only` | `lio_only` 发恒等静态 `map->odom`；`relocalization` 走 small_gicp + PCD |
| `mid360_tag_filter` | `strict` | MID360 CustomMsg 抽样前质量门，建图/导航共用。`strict` 要求 `(tag & 0x3F)==0`；`reject_adhesion` 在旧门上拒绝粘连差；`legacy` 恢复旧门。覆盖 Point-LIO YAML 同名设置，切换须重启；不作用于 PointCloud2 雷达类型 |
| `mid360_self_filter` | `configured` | 自车过滤：`configured` 沿用 Point-LIO YAML；`off` 强制关闭；`chassis_520` 加载半径 0.361 m、雷达坐标 z=0.310–0.520 m 的底盘圆柱配置，只允许 `inverted_520`。建图/导航共用，切换须重启；新车 `first-trial` 默认选 `chassis_520` |
| `start_terrain_obstacles` | `true` | 正式障碍链；关闭且没有外部地形来源时，最终许可门拒绝输出速度 |
| `robot_radius` | `""` | 非空时同时覆盖 local/global 圆半径，并保留至少 0.20 m 软膨胀区；必须来自整车旋转包络加余量，拒绝与多边形 footprint 混用 |
| `nav2_params_file` | `""` | 显式指定 Nav2 参数文件。留空让 `sisyphus_bringup` 按规则选 profile |
| `start_legacy_decision` | `false` | 启动 symlink 的旧 `sentry_decision`，并同时启动 `cmd_spin_bridge` 做类型转换与定频重发 |
| `livox_topic` | `/livox/lidar/pointcloud` | 供 health 监控与规范化使用的 PointCloud2 侧输出 |
| `lidar_mount` | `legacy` | Mid360 安装 preset，透传给 RSP 的 URDF。`legacy`=老哨兵；`inverted_520`=新哨兵当前倒置标称（点云原点离地 520 mm，IMU 离地 0.56412 m）。高度由 SW 522.1 mm 与带载尺量约 519 mm 收敛；方向、水平偏置及随动关系仍待现场确认 |

## 按用途分组的说明

### 地图与运行模式

`slam:=false`（默认）是导航链，`slam:=true` 是建图链，两者互斥：建图分支 include
`mapping.launch.py`，启动 lio-only `localization.launch.py` 以提供 Point-LIO/pose_adapter
TF，但**不启动** `sisyphus_bringup`、Nav2 控制或 bridge。

因此 `slam:=true` 时 `world` 完全不生效——没有任何环节去读地图 stem，建图产物的命名由
`map_saver_cli -f` 决定。

建图子入口的 `mapping_terrain_params_file` 默认指向 sentry_localization 的
`config/mapping_terrain.yaml`，与导航参数独立。当前近远场统一保留相对地面高度 <0.65 m，
对应接近且不超过 0.60 m 的整车高度与 0.05 m 余量；SLAM 按最高 5 Hz 接收静止扫描。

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
该静态 profile 的 `allow_unknown=false`，全局膨胀层 `inflate_around_unknown=true`；
不把尚未观测的地面当作可通行区域。整车不能跨越的已知区域仍须在地图中标成占用。

`use_sim_time:=true` 时改选 `nav2_params_simulation.yaml`（由实车配置派生，测试逐键断言
除白名单外完全一致）。

> ⚠ 把 `start_terrain_obstacles` 和 `use_static_map` 同时设成 `false` 会选中
> `nav2_params.yaml`。该 profile 的两个 costmap 订阅不存在的 `/scan`，Nav2 会在**没有任何
> 真实障碍输入**的退化 costmap 上照常规划并输出控制量，不会报错。文件头有安全警告。

### 执行器链

`use_serial:=true mock_serial:=false` 会让 `sentry_bridge` 打开 `device_name`，按包内
`src/sentry_bridge/PROTOCOL.md` 的 wire v3 真实收发 `0xA1/A2/A3` 与 `0xB1/B2/B3/B4`。
实车入口使用 `/dev/gimbal`；pty/伪下位机已
覆盖主机侧编解码和串口行为，但真实 CDC、电控 CRC/LEN、固件 watchdog 和设备独占仍未联调。
默认 mock 只用于无硬件启动，不会让 safety gate 放行真实速度。

`cmd_vel_output_topic` 只在隔离 bench/legacy 测试时重映射；当前 competition 主线保持默认 `/cmd_vel`
并由 `sentry_bridge` 作为唯一电控串口 owner 消费。

### 速度链与 `safety_gate`

```
Nav2 → /cmd_vel_nav2_result → cmd_vel_adapter → /cmd_vel_gated
     → safety_gate → cmd_vel_output_topic（默认 /cmd_vel）→ sentry_bridge
```

`/cmd_vel_gated` 是**内部接线，刻意不做成参数**：若可配，就会有人把它配成等于
`cmd_vel_output_topic`，那样 adapter 的输出直达 bridge、门自己短路 —— 而门照样发布
状态、照样"在工作"，没人会发现。

门的位置在 `cmd_vel_adapter` **之后**是刻意的：adapter 是 `/cmd_spin` 的汇入点，门若
放在它之前，自旋注入的 `angular.z` 会绕过门。门检查健康、地形新鲜度并执行末级限速，
不做任何坐标旋转。

正式导航固定要求 `/terrain_map` 和 `/terrain_map_ext`：frame 为 `odom`，来源戳与接收
年龄均不超过 0.3 s。断流、未来戳、错误 frame 或冻结时间戳会拒绝许可；恢复后重新经过
0.5 s 健康保持。无首个 Goal 时 `cmd_vel_stale` 是正常等待，但仍不放行速度。

`legacy_nav_validation=true` 除 MPPI 覆盖外，还在最终门将平移模长限制为 0.35 m/s，
将自旋限制为 0；恢复行为和 `/cmd_spin` 都无法绕过。它不提供加速度限制，也不是实车
停止距离标定。独立台架子入口的 `require_terrain` 默认为 false，不能据此推断正式入口也不要求地形。

> **默认配置下这道门会拒绝放行速度，直到真实 bridge 健康。** `gate_require_bridge` 默认
> `true`；mock、端口未开、B3 超时、版本不匹配、timeout latch 或保留位异常都会让
> `sentry_bridge` degraded，门持续输出零速。实车 wire v3 必须显式使用
> `use_serial:=true mock_serial:=false device_name:=/dev/gimbal`，并先确认
> `BridgeStatus.online=true degraded=false`。pty/伪下位机已通过，但真实 CDC、电控 CRC/LEN、
> 固件 watchdog 和设备独占仍未联调，不得用 `gate_require_bridge:=false` 冒充互操作证据。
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

### 兼容参数：`use_odin`

`competition.launch.py` 与旧 `sim_nav.launch.py` 保留该参数；传 `true` 时打印明确提示，
不会启动 Odin 节点。副链通过 `sentry_odin_overlay` 的独立 opt-in 入口启动，SDK 依赖
仍封闭在该包内，默认 `COLCON_IGNORE` 不变。

## 相关文档

- 现场操作流程：`docs/guide/README.md`
- 链路与 TF owner 事实：`docs/current/运行链路.md`
- 无实车验证：`src/sentry_simulation/README.md`
- 参数背后的架构取舍：`docs/DECISIONS.md`
