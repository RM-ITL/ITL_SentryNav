# sentry_bringup

> **操作流程不在本文。** 怎么建图、怎么跑导航、怎么排障，见 `docs/guide/README.md`。
> launch 参数的完整表见同目录的 `LAUNCH_ARGS.md`（唯一权威表，被测试锁定）。
> 本文只说这个包的**边界与入口**。

## 二维栅格建图

`competition.launch.py slam:=true` 已接入真实建图链：Point-LIO/pose_adapter 提供纯里程计，terrain 点云转换为 LaserScan，slam_toolbox 生成 `/map`。该分支不启动 Nav2 控制链和 bridge，使用人工遥控完成采集。

terrain 离地切片使用 intensity；投影先输出 `/mapping/scan_raw`，再由
`sentry_sensor_pipeline/mapping_scan_gate` 去除无有效测距的扫描，送入 `/mapping/scan`。
建图使用独立 `mapping_terrain.yaml`，按不超过 0.60 m 的整车高度加 0.05 m 余量，
统一近远场窗口。近场来源失效时暂停整帧，SLAM 按最高 5 Hz 接收静止扫描。
地图保存需要显式设置 `--free 0.196`，防止当前 Humble 将 PGM 未知色重载为空闲；完整
命令见本地 `docs/guide/10-录包建图与导航.md`。
`nav.sh` 会在地图配对检查后解码 P2/P5 像素并校验元数据，损坏文件不会作为有效新图提交。

`slam:=true` 时 `world` 不生效。该分支启动 lio-only `localization` 提供
Point-LIO/pose_adapter TF，但不启动 `sisyphus_bringup`、Nav2 或 bridge；产物命名由
`map_saver_cli -f` 决定，之后用 `./nav.sh export-map/deploy-map` 部署。

完整现场流程（含健康门、闭合误差判据、投影调参）见 `docs/guide/02-真车建图.md`。

第一版导航默认 `localization_mode:=lio_only`、`use_static_map:=true`：map_server 提供静态拓扑，Point-LIO 提供定位，不启动 AMCL/GICP。

本包只负责入口和节点编排，不实现坐标转换、速度计算、定位或串口协议。
唯一维护的实车总入口是 `competition.launch.py`；`mapping.launch.py` 是其中的建图分支。
`sim_nav.launch.py` 与 `sensor_only.launch.py` 保留历史小型入口，不代表当前完整主链。

正式导航固定检查两路地形点云的新鲜度。首轮 `legacy_nav_validation=true` 既限制 MPPI，
也在最终许可门将平移模长限制为 0.35 m/s，并禁止独立自旋。关闭地形启动不会自动解除地形许可要求。
所有参数、默认值与限制见 [LAUNCH_ARGS.md](LAUNCH_ARGS.md)；现场操作命令统一见项目 `docs/guide/`。

`robot_radius` 可一次覆盖两个 costmap 的圆形包络，并保持至少 0.20 m 的软膨胀区。
半径需由整车最大旋转包络加余量确定；默认配置里的 0.25 m 不是新车标定结果。
静态导航的 local/global costmap 都先加载同一 `/map`，叠加实时障碍后膨胀未知边界，
让 MPPI 和退让也受地图禁行约束。两层均不清空当前轮廓覆盖的地图格；自身回波需在感知输入中排除。
隧道、台阶等已观测的禁行区域仍须标成占用，地图对齐与车体包络仍需现场核对。

新车首轮使用仓库 `nav.sh first-trial` 包装入口，内部仍调用 competition。它固定 inverted_520、
首轮低速与零自旋，强制填写半径和 trial_ 新地图名。导航先保持末级零速，实际栈的预检通过后
才解除启动保持；超时或查询失败停止本次启动。建图阶段仍由人工遥控，本入口不限制遥控速度。
入口直接展示预检失败项、观测值/要求值和证据位置，报告缺失/损坏或总结果与逐项结果矛盾不能放行。
`nav.sh record` 转交现有实车录制器；`doctor` 默认只查本机环境/来源，显式 runtime 模式复用运行预检。
`nav.sh verify` 区分静态、包级、旧 mock、主链无输入和完整仿真；quick/full 的历史映射在帮助中列明。
主链无输入验证显式关闭 `start_livox_driver` 并保持 mock/零速，只证明加载与接线。
持久 DDS 的模板在 `config/fastdds_unicast.xml`，由 `scripts/fastdds_profile.py` 显式生成，
`nav.sh local-rviz` 默认组播，显式 peer/profile 时打印文件路径、哈希与 peer 并拒绝丢失文件。

已安装的 `check_runtime_readiness` 只读检查数据、TF 来源、生命周期和有效参数。
它核对两套地图策略与 adapter 的结构化状态。门必须健康，或在 TF 正常且 adapter 明确
报告 `cmd_vel_stale`、门仅报告 `frame:unhealthy` 时等待新命令；上述可用状态须连续至少 2 秒。
门自身的 `cmd_vel_stale` 表示接收不到 adapter 的定频输出，按故障处理；缺源、非法速度、
地形故障、混合诊断、恢复保持和旁通也不能豁免。
TF 来源由辅助可执行文件 `tf_ownership_probe` 读取真实 GID，兼容 Humble 的 Python 接口限制。
该工具不发送速度、Goal、复位或生命周期切换请求；通过不代表实车运动学和地图对齐已验收。

mapping 模式还要求至少三条地图、至少两次测量戳推进、最新接收与测量年龄不超过 2.5 s，
且没有时间回退；导航静态地图保留缓存语义。`--startup-held` 只供新车包装入口的保持阶段使用，
要求真实 startup_inhibit 参数为 true，并核对保持背后的全部状态，不豁免其他故障。

`use_odin` 是保留参数，当前没有实现启用路径。Odin 与可选诊断包默认不进入构建图。
配置能够解析不代表节点激活、障碍输入、串口或实车闭环已通过。
