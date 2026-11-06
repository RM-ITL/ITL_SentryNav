# sentry_bringup

> **操作流程不在本文。** 怎么建图、怎么跑导航、怎么排障，见 `docs/guide/README.md`。
> launch 参数的完整表见同目录的 `LAUNCH_ARGS.md`（唯一权威表，被测试锁定）。
> 本文只说这个包的**边界与入口**。

运行数值与原生配置统一维护于仓库根 `config/`，见根 `config/README.md`。
`tuning.yaml` 是 @5 显式清单，不是所有参数值的单文件；本包仍只编排，不建立第二套默认。
first-trial 正常启动默认选择根配置，由安装实现自动准备本次 bundle；只改已知 YAML 无需先生成、构建或手工 plan。
首次升级实现仍须构建；直接 competition/mapping launch 是兼容安装工厂路径，不自动采用全部根配置。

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
实车操作入口为 `nav.sh first-trial`，消费固定计划；`competition.launch.py` 与其 mapping 分支保留直接启动兼容。
`sim_nav.launch.py` 与 `sensor_only.launch.py` 保留历史小型入口，不代表当前完整主链。

正式导航检查两路地形点云的新鲜度，预算和限幅来自本次冻结 YAML。首轮默认 MPPI 每轴与门模长均为
0.35 m/s、自旋 0；这些是可改工作点，没有额外固定上限。关闭地形启动不会自动解除地形许可要求。
所有参数、默认值与限制见 [LAUNCH_ARGS.md](LAUNCH_ARGS.md)；现场操作命令统一见项目 `docs/guide/`。

`robot_radius` 可一次覆盖两个 costmap 的圆形包络，并保持至少 0.20 m 的软膨胀区。
半径需由整车最大旋转包络加余量确定；默认配置里的 0.25 m 不是新车标定结果。
静态导航的 local/global costmap 都先加载同一 `/map`，叠加实时障碍后膨胀未知边界，
让 MPPI 和退让也受地图禁行约束。两层均不清空当前轮廓覆盖的地图格；自身回波需在感知输入中排除。
隧道、台阶等已观测的禁行区域仍须标成占用，地图对齐与车体包络仍需现场核对。

新车首轮使用仓库 `nav.sh first-trial` 包装入口，内部编译并消费 entry@4 的固定计划。它选择 inverted_520、
lio_only，使用 YAML 或明确 CLI 的半径与合法地图名；不要求 trial_ 前缀。导航先保持末级零速，实际栈的预检通过后
才解除启动保持；超时或查询失败停止本次启动。建图阶段仍由人工遥控，本入口不限制遥控速度。
入口直接展示预检失败项、观测值/要求值和证据位置，报告缺失/损坏或总结果与逐项结果矛盾不能放行。
`nav.sh record` 转交现有实车录制器；`doctor` 默认只查本机环境/来源，显式 runtime 模式复用运行预检。
`nav.sh verify` 区分静态、包级、旧 mock、主链无输入和完整仿真；quick/full 的历史映射在帮助中列明。
主链无输入验证显式关闭 `start_livox_driver` 并保持 mock/零速，只证明加载与接线。
持久 DDS 的维护模板在根 `config/communication/dds/fastdds_unicast.xml`，由 `scripts/fastdds_profile.py` 显式生成，
`nav.sh local-rviz` 默认组播，显式 peer/profile 时打印文件路径、哈希与 peer 并拒绝丢失文件。

已安装的 `check_runtime_readiness` 只读检查数据、TF 来源、生命周期和有效参数。
它核对两套地图策略与 adapter 的结构化状态。门必须健康，或在 TF 正常且 adapter 明确
报告 `cmd_vel_stale`、门仅报告 `frame:unhealthy` 时等待新命令；连续健康/可用时间来自本次 application YAML（当前默认 2 秒）。
门自身的 `cmd_vel_stale` 表示接收不到 adapter 的定频输出，按故障处理；缺源、非法速度、
地形故障、混合诊断、恢复保持和旁通也不能豁免。
TF 来源由辅助可执行文件 `tf_ownership_probe` 读取真实 GID，兼容 Humble 的 Python 接口限制。
该工具不发送速度、Goal、复位或生命周期切换请求；通过不代表实车运动学和地图对齐已验收。

mapping 模式还检查有效地图数量、测量戳推进、接收与测量年龄（当前 YAML 默认为 3 条、2 次、2.5 s），
且没有时间回退；导航静态地图保留缓存语义。`--startup-held` 只供新车包装入口的保持阶段使用，
要求真实 startup_inhibit 参数为 true，并核对保持背后的全部状态，不豁免其他故障。

`use_odin` 是保留参数，当前没有实现启用路径。Odin 与可选诊断包默认不进入构建图。
配置能够解析不代表节点激活、障碍输入、串口或实车闭环已通过。

参数系统第二批支持 first_trial/navigation、first_trial/mapping、standalone_frame、simulation、
production_sim 五个固定入口；`entry.py` 负责安装态输入/资源/策略，`entry_runtime.py` 只消费固定产物。
旧 execution 切片与 mock 台架兼容保留，不能据此绕过完整入口策略。
新完整计划使用 entry@3；entry_contracts.py 冻结旧 @1/@2，不把新扫描门/仿真字段补进历史证据。

`nav.sh first-trial` 现在编译一次安装态计划，由 `planned_entry.launch.py` 消费同一 bundle。
可选 `--config` 支持完整 tuning@2/@3 或模块化 @4 数据；@3/@4 可声明原登记的 native 槽，
未登记/受保护改动仍拒绝。编译器始终来自安装，业务前执行原独立策略；
首轮 Nav2 覆盖直接在该 bundle 中派生，不要求改工厂安装覆盖。冻结后不重读原配置。
导航在原预检后串行采集参数、按本次 receipt 核对，再重新确认健康和地图，最后才走原解除保持接口；
请求、服务结果和回读分别记事件。数据缺失、漂移、身份错误或预算不足均不解除保持。
`check_runtime_readiness` 与计划共用纯安全规则，原标准不跟随用户配置放宽。

启动期限同时约束参数采集、比较、健康/地图复核及 release 服务等待和回读；发送请求前再次
检查剩余时间、中断和入口存活。已发送请求后确认或回读失败会记录 `release_failed` 并停止本次栈，
不能把客户端超时当作门从未收到请求。失败记录清除旧的 release 确认证据。

分阶段 receipt 只证明该阶段登记的进程/节点，capture 和 run_attested compare 的 `--role`
必须在这个范围内；未指定时仍选择完整计划，跨阶段范围会失败。capture 在初始化 ROS 前检查
归属。launch 的进程事件与 release 客户端共同锁定同一 receipt，更新时读取最新状态，避免
放行事件覆盖进程退出；事件与原子替换也在同一锁内完成。

plan/explain/compare 不连接 ROS graph；plan/explain 的默认 stdout 保留 JSON，显式
`--format text` 才显示摘要。原生定位使用 `explain --plan` 的 role/node/parameter 三项 selector，
维护源与生成/安装产物分开；只解释已冻结的来源，不从当前文件补造旧说明。
capture 是显式有界查询，不 set/reset。预检、计划采集和
旧录制器批次共用本机域查询所有权，避免新增全量查询叠加；原录包保全语义与四路 legacy 上限保留。
新采集/预检最多一个未决服务请求，超时后不重发；原始失败和不完整证据保留。

已知未消费参数单列，只有经过版本/源码/实际声明验证的名单才可排除；其它缺项仍失败。
参数相等、计划可执行都不等于 readiness 或实车验收。操作、边界与复验见唯一 E/docs 的 guide/23。
