# ITL_SentryNav MANIFEST

本文是 `ITL_SentryNav` 仓库的真源码 / 符号链接 / opt-in 分类的真源。任何包的新增、搬移、淘汰必须**先**改本文，再改实现。

外部依赖的来源锁为根目录 `SOURCE_LOCK.json`（schema_version=2），覆盖下方六项外部来源，分别记录
仓库 HEAD、仓库与子目录 dirty 状态、逐文件哈希和完整子目录哈希。`scripts/check_source_lock.py`
在 quick/full 检查和代码同步前执行：零条、漏项、缺失目录、内容漂移均失败。对仍指向登记上游的
符号链接，还核对当前仓库 HEAD 和两项 dirty 状态；实体化副本只核验完整内容和声明格式，
HEAD/dirty 是未独立核验的来源声明，结果显式报告这一区别。不能从内容相同推出相同 Git 历史。
声明本身随 SOURCE_LOCK.json 纳入交付 Git 和归档哈希；交付快照核验会拒绝声明文件被修改。
冻结归档和交付分支将下表外部符号链接实体化，仍按来源锁保留其来源与修改边界。

文件模式统一使用 `scripts/source_file_modes.py` 的规则：含 shebang 的脚本为 0755，其余文件为
0644；不继承挂载盘统一赋予的执行位。来源锁的 executable_bits 记录该规范值，冻结归档也实际
写入该模式。重建目录默认另核对实际执行位；仅源盘不支持 POSIX 权限时可显式跳过，交付检查不得跳过。

`small_gicp` 的固定来源由 `src/small_gicp_relocalization/cmake/small_gicp_revision.cmake`
统一声明（当前为 `78f2e7a221720625eb95271ad9da21a04fb77f86`）；远程 build 和 CMake 共用
`check_small_gicp.py` 核验所选目录的 revision/dirty，显式 `FETCHCONTENT_SOURCE_DIR_SMALL_GICP` 也须通过。
机器配置在 `config/machines/`，覆盖顺序为命令参数、环境变量、选定 JSON、通用默认值。
冻结与内容核验入口为 `scripts/freeze_workspace.py`，归档实际源码、机器配置、地图和解引用依赖；
系统 Humble 与 Livox SDK 仍需由环境提供。本地 docs/guide 不进入 Git、冻结清单或代码同步。

## 流水线配置集中（2026-10-18）

根 `config/` 按 sensors/localization/perception/planning/control/communication 分配唯一人工维护源，
robot 保存机械事实、profiles 保存场景差异。地图/PCD、第三方锁定源码/示例与测试夹具不迁移。
逻辑键使用 tuning@5 入口，明确引用功能源、profile、resources 与 application；旧 tuning@2/@3/@4 保留原数据引用边界。
`sentry_config` 的布局/源加载模块登记根配置到既有包安装资源及 Nav2 逻辑片段的对应关系；
生成/安装 YAML、xacro/SDF 是产物，不是第二套维护源。组件运行默认从配置读取，代码保留绑定和安全不变量。
Nav2 原生公共段按功能维护，现有生成器继续合成完整 ROS 文件；不改变数值、控制器、TF/串口 owner 或首轮策略。
部署/冻结必须包含全部引用配置；source preview、安装、显式数据和来源说明共用该加载链，不能静默 fallback。
补充登记：`sentry_config/localizationgen.py` 从公共 Point-LIO 原生配置与六项仿真差异生成既有
完整仿真 YAML，`scripts/compose_localization.py` 提供生成/漂移检查；不复制另一份人工维护全量参数。
URDF 维护模板集中到 `config/robot/description/`，由既有 `compose_geometry.py` 生成包内 xacro。
正常入口使用 `entry@4/readiness@2`，自动准备并冻结所选数据及预检预算；旧 entry@1/@2/@3 契约不追补新键。
`mppi_contract.py` 校验 Nav2 1.1.20 的字段表示、周期/shift 和真实中间值；原生已知参数由声明/类型元数据解释，
不按旧三项白名单或固定试车值审批。日常改所选 YAML 后下一次正常启动自动采用，首次代码升级仍须构建。

## 工程维护与部署输入

`nav.sh` 为入口，CLI 参数解析在 `scripts/nav_options.sh`，远端命令、地图事务、地图操作、
部署与 RViz 分别在 `scripts/nav/` 的独立模块。源码同步先由 `scripts/stage_deployment.py`
生成本地暂存副本：仅采用已登记到 Git 索引的工作树文件，保留 tracked dirty 内容并记入身份；
拒绝未登记的可部署源码与符号链接，不同步缓存；使用同一 0755/0644 模式规则。
实车 reality 地图/PCD 仍由独立地图事务保护。`deployment_manifest.json` 记录逐文件内容与模式，
与源码同一次传输，不把 Git HEAD 当成完整部署身份；仍须另验构建及运行状态。

`scripts/workspace_guard.py` 维护 first-trial 的共享运行租约与 sync-code/build 的独占维护租约，
锁和未完成维护标记位于本工作区 `outputs/`。维护前只读扫描目标工作区遗留进程，不自动停栈；
helper 随远端命令传送，首次升级不依赖 NUC 已安装它。失败/中断保持标记，完整构建及配置检查成功
才清除；部分包构建不宣称整栈可启动。它是协作入口防错，不是原子发布、自动回滚或权限边界；
未协作的直接启动仍须现场停栈和独立身份核对。

## 2. 最小维护保护与候选保全（10-16）

- 正式 first-trial 从安装态计划编译到栈清理持有工作区共享租约；同一工作区的 `sync-code`/`build` 持有独占租约并拒绝并发，不自动停止任何业务；维护前按绑定只读检查目标 workspace 遗留进程，不发送信号。
- 守卫由本机固定源码传入远端，首次升级不依赖 NUC 已安装；同步/构建保留未完成标记，完整默认构建加配置检查成功才清除，部分包构建保持 first-trial 拒绝。
- 完整 dirty 候选（716 份源码、原 index、HEAD、补丁）已保全与恢复校验；`index_original` 以基线为准（本批一次 `git add -N` 误改已逐字节恢复）。
- 这是协作入口防错与失败保持，不是原子发布、自动回滚、权限隔离或实车安全认证；旧直接启动仍须现场停栈与独立身份核对。

Nav2 人工维护源在根 `config/control/`、`perception/`、`planning/`、`localization/` 和
`profiles/nav2/`，由 `resources.yaml` 明确登记；开发工具合成包内四个完整
`config/nav2_params*.yaml`。构建和安装检查来源/产物一致，不增加运行时隐式继承或 glob 覆盖。
机器、几何、设备、算法与场景按功能分别维护，不合成一个巨大 YAML。
`config_inventory.py` 同时索引根配置与源码声明；现场最终值仍以固定计划和运行快照为准。

第二轮运维维护：`scripts/nav/map_transactions.sh` 保留兼容加载入口，
`scripts/nav/map/` 分离路径/内容校验、本地提交与远端事务调度；`map/remote/` 是发送给
远端 Bash 的普通脚本，不依赖远端预装同版本工具。提交、备份状态、清理和回滚各自维护，
路径参数仍由调度层引用，事务备份保留到安装后校验完成。
`scripts/run_with_recording.sh` 保留仿真录制入口，`scripts/recording/` 分离锁/路径、
进程身份、启动保护、启停和状态持久化；不改变 PID 身份或时间/收尾语义。
`scripts/clean_sim_runtime.sh` 的 bridge 识别由 `scripts/sim_bridge_identity.py` 核验：
同会话、同工作区可执行文件、PID/启动时间与固定 PTY 计划/receipt 必须一致；兼容旧显式 PTY 参数。
身份不完整时不发信号，并拒绝零残留 PASS；不把物理串口桥或另一会话作为仿真清理目标。
`scripts/evidence_tool.py` 与 `scripts/evidence/` 提供实验包分层检查、可恢复本地归档及
显式 SSH 取包。归档数据和新检查报告分开，源端始终保留；传输一致、当前内容完整、模式
必要话题、参数及安装身份分别报告，任何通过标记都不等于实车效果验收或删源许可。
`scripts/verify_safety_chain.py` 与 `scripts/safety_chain_probe.py` 在独立 localhost ROS 域、
唯一命名空间和内核 PTY 中验证已安装的 adapter→gate→bridge。复用仓内假下位机的 wire-v3
编解码；只创建测试 PTY，不接受物理串口路径。记录实际参数、故障事件、状态/速度与 A1
字节级输出；这是软件安全链验证，不是实车制动距离验收。

配置共源：根 `config/robot/geometry.yaml` 保存名义安装常量，`robot/description/` 和
`robot/simulation/` 保存模型模板；`scripts/compose_geometry.py` 生成包内 xacro 与两份 SDF。
`scripts/compose_localization.py` 从 Point-LIO 公共源与六项仿真差异生成完整仿真 YAML；
`scripts/config_contracts.py` 从 Nav2 terrain 共同源生成建图 YAML。以上产物不人工调参，
生成/安装一致不把名义机械值变为实测标定。
独立 `sentry_config` 读取根 `config/tuning.yaml`（工厂 @5 显式数据图，兼容 @2/@3/@4）和登记功能源。
数值/场景差异只在根配置，类型/绑定/独立安全契约在代码；注释与来源从同一读取字节冻结。
旧 modules 不活动；profiles 由入口明确引用，不按目录存在性回退或扫描。
plan/explain 默认 JSON 保持；`--config` 只完整替换支持的逻辑数据集，@3/@4 可声明原生登记槽，
旧格式未声明 native 槽仍用安装工厂源；@5 不混用旧槽。已知数值按类型/表示/算法关系校验，
结构/owner、来源和实际运行身份继续检查；新 execution@2 使用当前数值规则，execution@1 保留冻结解释。
所有构造期输入仍按新计划/冷启动生效，不能以参数 set 成功推断插件已更新。
构建约束：`sentry_description`、`sentry_simulation`、`sentry_localization`、`sentry_config`、
`sisyphus_nav` 的构建期检查调用仓库根 `scripts/`，因此这些包只能在整仓目录结构中构建；交付暂存、冻结归档与
NUC 同步都包含 `scripts/`，单独拷出某个包构建会失败（fail-closed）。

现场分析入口为 `scripts/analyze_navigation.py` 与 `scripts/evidence/navigation*.py`：
只读最终化 SQLite bag，分开记录 action 身份与 controller 日志区间；位姿/TF/地图匹配受时间、
坐标和覆盖边界约束。生成可复算 JSON、时间线与窗口空间图，不给障碍点自动赋予物理真值。

## 真源码

- `src/sentry_config/` — 项目配置解析、冻结、派生与来源追踪；根 `config/` 是唯一人工维护源，按功能安装到自身 share/兼容消费包；不持有节点、设备、TF 或安全许可。layout 固定安装槽，nav2gen/localizationgen 生成原生数据，data 区分数据与安装实现身份，migration 仅离线转换，inspection 只解释冻结记录。
- `src/sentry_bringup/sentry_bringup/` — 完整入口计划、结构/身份契约、receipt/阶段、有界采集与固定产物消费；支持首轮导航/建图、独立 frame、普通/生产仿真。entry 计划带语义版本（当前 entry@4，旧 @1/@2/@3 冻结保留），`entry_contracts.py` 保留旧版契约供解释/比较分派。通用 plan/资源/YAML/比较在 sentry_config；不反向依赖业务包。
- `src/sentry_interfaces/` — 跨包消息接口（新建于 sentry_nav_ws，S1 阶段迁入本仓）
  第二轮新增并行 `HealthState` 原因位/源状态接口及公共构造头文件；保留既有
  SensorHealth/BridgeStatus/TfContractStatus 的字段和序列化。新状态随原话题追加 `/state`，
  生产者直接从判断条件生成原因，预检支持旧生产者并在观察到新协议后严格检查它。
- `src/sentry_description/` — URDF/xacro + robot_state_publisher launch（同上）
- `src/sentry_frame_adapter/` — `fake_yaw_base ↔ big_yaw_link` TF + 速度旋转 + `cmd_spin` 注入（同上）
- `src/sentry_sensor_pipeline/` — Mid360 真实驱动边界层（CustomMsg/PointCloud2/IMU 语义与时序校验、拒绝无效输入、IMU frame 规范化、有效频率 health）+ 首次上电静止 bag 的 QoS/离线门禁 + 建图前空扫描过滤；Point-LIO 订阅校验后的流
- `src/sentry_localization/` — `map → odom` owner 契约（同上，当前契约函数，S2 真实化）
- `src/sentry_bridge/` — **电控**串口（`/dev/gimbal`，USB CDC）唯一 owner（同上；mock 与真串口双模式，真串口 2026-08-31 起可用）。⚠ 不是"唯一的串口 owner"，裁判系统另有一个，见下方 `referee_driver`
- `src/sentry_bringup/` — launch 编排入口（同上）
- `src/sisyphus_nav/` — Nav2 配置（MPPI + SmacPlanner2D + 完整 Recovery BT）+ `odom_bridge`（新建于 sisyphus_nav_ws，S1 阶段迁入本仓）
- `src/sentry_simulation/` — Ignition Gazebo 仿真（2026-07-26 新建）。仿真 SDF 的雷达安装几何与 `sentry_description` 的 URDF 由同一份 `geometry.yaml` 经 `compose_geometry.py` 生成，构建期检查漂移，测试另核 IMU 离地高度；只提供传感器数据，定位与导航复用实车 launch。用于在无实车时验证感知几何（costmap 高度门等）
  - 生产配置集成入口采用真实 `sentry_bridge` + 仿真分配的 PTY；`sim_production_fixture` 仅持有 PTY 对端并复用 bridge 的协议测试 fixture，不打开物理设备。名义 520×500 仿真碰撞箱为显式模型假设，不代表实测扫掠包络。
- `src/small_gicp_relocalization/` — GICP 重定位（S2.B fork 自 ITL_SentryUpstream @ e327af97，加 `tf_publish_with_odom_stamp` 参数修复 P0 时间戳）
- `src/pb_nav2_plugins/` — Nav2 扩展插件（S2.F.1 fork 自 ITL_SentryUpstream @ e327af97，加 `pb_nav2_costmap_layers` 唯一库名修复，避免与 Nav2 自身 `liblayers.so` 冲突）
- `src/point_lio/` — Point-LIO 里程计（2026-07-26 fork 自 ITL_SentryUpstream @ e327af97，修 `laserMapping.cpp` 两处 `reserve()` 后下标写入的越界 UB）；诊断 `/path` 使用 `include/bounded_path.hpp` 保留至多 1000 个最近样本、steady 时钟限制至多 5 Hz，header 继承最新测量戳，不改变 odom/点云/估计器。
- `src/loam_interface/` — 2026-09-08 从当前上游目录 fork，修复落地变换未初始化时发布错误点云；来源文件哈希保存在本轮 mapping_fixes 证据中
- `src/terrain_analysis_ext/` — 2026-09-08 从当前上游目录 fork，保留近场来源时间并在失效时暂停输出；上游目标保持只读

### 计划新增（协议已定，代码未落地）

按本文开头的规则，**包必须先在 MANIFEST 登记再落地**，所以先记在这里。

- `src/referee_driver/` — **裁判系统**串口（`/dev/referee`，真 UART 115200 8N1）唯一 owner。
  独立包，**与 `sentry_bridge` 无耦合**：不共享协议代码（用裁判系统官方帧格式，不是本仓 wire v3
  协议），不互相依赖，不读对方的设备节点。当前协议真源 `src/sentry_bridge/PROTOCOL.md §1.2`；`docs/reference/SERIAL_PROTOCOL.md` 仅作历史 wire v2 追溯。

  落地时三条硬要求（§1.2 已写明）：CRC8 与 CRC16 都必须真校验（真 UART 没有 CDC 的硬件校验
  兜底）；必须共地；必须有独立 udev 规则固定 `/dev/referee`（转接板多为 CP2102/CH340，
  `idVendor` 与电控的 `0483` 不同，不固定会与 `/dev/gimbal` 争抢 `ttyUSB*` 编号）。

  ⚠ 它的存在是**红线 1 收窄的原因**：旧口径「比赛主链只有一个串口 owner」是裁判系统还走电控
  透传（`0xCF`）时的说法，协议改直连后已不成立。现口径见 `ARCHITECTURE.md §8.1` 的链路表。

### 已淘汰

- `sentry_nav2/`（曾在 sentry_nav_ws 中）— 阶段 1 弱 Nav2 配置（DWB + Navfn + 无恢复），由 `sisyphus_nav` 完全取代。**S1 阶段未迁入本仓**，旧文件留在 sentry_nav_ws 归档目录作历史。

## opt-in 真源码（默认 COLCON_IGNORE 排除）

- `src/sentry_diagnostics/` — 健康监控 / TF 时间审计 / 降级触发器骨架；S5 起逐步真实化
- `src/sentry_odin_overlay/` — opt-in 真源码；启动外部 `odin_ws/src/odin_ros_driver` 的 Odin1 mode 0/2 入口，保留 `odin1_*` 原始 TF，提供 Odin topic/frame/time 适配与健康监视；不进入默认构建或默认 Mid360 运行链

## 上游通用符号链接

> 表名沿用历史分类。当前 Git 中这些目录都是实体化目录（不是 120000 符号链接），内容由
> `SOURCE_LOCK.json` 锁定，来源 HEAD/dirty 只是声明；见本文开头。

| Target | Source | 记录 commit hash | 默认构建 |
|---|---|---|---|
| `src/livox_ros_driver2` | `ITL_SentryUpstream/src/pb2025_sentry_nav/livox_ros_driver2` | `e327af97a57bb00560e990938e9b73c09d0630d9` | 按依赖 |
| `src/pb2025_robot_description` | `ITL_SentryUpstream/src/pb2025_robot_description` | `e327af97a57bb00560e990938e9b73c09d0630d9` | 按依赖 |
| `src/terrain_analysis` | `ITL_SentryUpstream/src/pb2025_sentry_nav/terrain_analysis` | `e327af97a57bb00560e990938e9b73c09d0630d9` | 按依赖 |
| `src/pointcloud_to_laserscan` | `ITL_SentryUpstream/src/pb2025_sentry_nav/pointcloud_to_laserscan` | `e327af97a57bb00560e990938e9b73c09d0630d9` | 按依赖 |

修改规则：只读参考。需要改动时先迁入新源码（从 symlink 升级为真源码），并在本文记录搬迁原因 + 新 commit hash。

## 过渡迁移符号链接

| Target | Source | 记录 commit hash | 默认构建 | 修改规则 |
|---|---|---|---|---|
| `src/Messages` | `ITL_AutoAim/src/Messages` | `8b7a05bcb926c5db9004b50c3e42c85a1b5e27c9` | 默认 | 不在本仓修改；字段变更前必须通知导航组并更新本表 hash |
| `src/sentry_decision` | `ITL_SentryUpstream/src/pb2025_sentry_nav/sentry_decision` | `e327af97a57bb00560e990938e9b73c09d0630d9` | 默认可见但 launch 默认关闭 | S5 前不修复旧 bug；S6 阶段由新建 `src/sentry_bt` 重写后归档；不创建 `sentry_decision_interface` |

### Messages drift 追踪

2026-09-10 当前采用 `8b7a05bcb926c5db9004b50c3e42c85a1b5e27c9`。
相对下方 05-15 基线，Messages 只在 Debug.msg 追加小陀螺观测字段；未改变本轮控制消息定义。
具体子目录内容和 dirty 状态已登记 SOURCE_LOCK.json。下列内容保留为 05-15 历史升级说明。

- 上一代 sentry_nav_ws 记录 hash：`2e75f22535ca06ccf52b292d422a7fb0875ab0e8`
- 本仓采纳 hash：`eda7d88cfc1f0b395a4b5031d3df5f9cb839330c`（2026-05-15 S1 阶段采集）
- 期间 .msg 变化范围（`git -C ITL_AutoAim diff 2e75f225 eda7d88c -- src/Messages/msg/` 实测）：
  - **仅** `Debug.msg` 追加 8 个字段（`pitch_vel`, `yaw_acc`, `pitch_acc`, `yaw_vel_gimbal`, `pitch_vel_gimbal`, `yaw_acc_gimbal`, `pitch_acc_gimbal`）
  - 向后兼容（仅追加，无删除/重命名/类型修改）
  - 影响面：`Debug.msg` 是调试用消息，不在 sentry_bridge / sentry_interfaces / sentry_decision 关键依赖路径上
- **本次升级安全**，无需破坏性处理

## 迁移来源表

| 当前位置 | 上一代位置 | 类型 | Source 当前 commit | 默认构建 | 修改规则 |
|---|---|---|---|---|---|
| `src/sentry_config/` | 2026-10-07 本仓新建 | 真源码 | N/A | 默认 | 配置解析独立于业务包；不复制 Nav2/terrain/几何真源，不给未迁移参数伪造最终值 |
| `src/sentry_interfaces/` | `sentry_nav_ws/src/sentry_interfaces/` | 真源码 | N/A | 默认 | 可在本仓修改；接口变更需同步更新 docs 与验证 |
| `src/sentry_description/` | `sentry_nav_ws/src/sentry_description/` | 真源码 | N/A | 默认 | 可在本仓修改；frame owner 变化必须先更新 `docs/reference/NAVIGATION_INTERFACE.md` |
| `src/sentry_frame_adapter/` | `sentry_nav_ws/src/sentry_frame_adapter/` | 真源码 | N/A | 默认 | 可在本仓修改；保持速度旋转唯一 owner |
| `src/sentry_sensor_pipeline/` | `sentry_nav_ws/src/sentry_sensor_pipeline/` | 真源码 | N/A | 默认 | 可在本仓修改；Mid360 为默认主链，Odin 不得成为默认依赖 |
| `src/sentry_localization/` | `sentry_nav_ws/src/sentry_localization/` | 真源码 | N/A | 默认 | 可在本仓修改；保持 `map → odom` owner 契约 |
| `src/sentry_bridge/` | `sentry_nav_ws/src/sentry_bridge/` | 真源码 | N/A | 默认 | 可在本仓修改；保持比赛串口 owner，不新增速度旋转 |
| `src/sentry_bringup/` | `sentry_nav_ws/src/sentry_bringup/` | 真源码 | N/A | 默认 | 可在本仓修改；启动入口只编排，不放业务逻辑 |
| `src/sentry_diagnostics/` | `sentry_nav_ws/src/sentry_diagnostics/` | opt-in 真源码 | N/A | 默认 `COLCON_IGNORE` 排除 | 仅显式 full/diagnostics 流程启用，不得污染默认依赖图 |
| `src/sentry_odin_overlay/` | `sentry_nav_ws/src/sentry_odin_overlay/` | opt-in 真源码 | N/A | 默认 `COLCON_IGNORE` 排除 | 外部 `odin_ros_driver` 由 `odin_ws` 提供；本包只做可选启动编排、消息契约校验、话题规范化和健康/TF 观测，不反向改写未经验证的 mode 2 TF，不向默认 Nav2 障碍链注入点云 |
| `src/sisyphus_nav/` | `sisyphus_nav_ws/src/sisyphus_nav/` | 真源码 | N/A | 默认 | 可在本仓修改；Nav2 主 base 维持 `fake_yaw_base`；cmd_vel 输出必须 remap 到 `cmd_vel_nav2_result` |
| `src/Messages` | `sentry_nav_ws/src/Messages` symlink | 过渡符号链接 | `8b7a05bcb926c5db9004b50c3e42c85a1b5e27c9` | 默认 | 不在本仓修改；字段变更前先通知导航组并更新本表 |
| `src/sentry_decision` | `sentry_nav_ws/src/sentry_decision` symlink | 过渡符号链接 | `e327af97a57bb00560e990938e9b73c09d0630d9` | 默认可见 launch 默认关闭 | S5 前不修复；S6 由 sentry_bt 重写后归档 |
| `src/livox_ros_driver2` | `sentry_nav_ws/src/livox_ros_driver2` symlink | 上游通用符号链接 | `e327af97a57bb00560e990938e9b73c09d0630d9` | 按依赖 | 旧上游只读参考 |
| `src/point_lio` | `sentry_nav_ws/src/point_lio` symlink → 2026-07-26 fork | 真源码（已升级） | `e327af97a57bb00560e990938e9b73c09d0630d9`（fork 起点） | 按依赖 | 2026-07-26 fork 修 `reserve()` 越界 UB；定位策略改动仍应先进入 `sentry_localization` 契约；上游有更新时手动 cherry-pick |
| `src/small_gicp_relocalization` | `sentry_nav_ws/src/small_gicp_relocalization` symlink → S2.B fork | 真源码（已升级） | `e327af97a57bb00560e990938e9b73c09d0630d9`（fork 起点） | 默认 | S2.B fork 加 `tf_publish_with_odom_stamp` 参数修复 P0；上游有更新时手动 cherry-pick |
| `src/pb_nav2_plugins` | `sentry_nav_ws/src/pb_nav2_plugins` symlink → S2.F.1 fork | 真源码（已升级） | `e327af97a57bb00560e990938e9b73c09d0630d9`（fork 起点） | 按依赖 | S2.F.1 fork 加 `pb_nav2_costmap_layers` 唯一库名修复；上游有更新时手动 cherry-pick |
| `src/pb2025_robot_description` | `sentry_nav_ws/src/pb2025_robot_description` symlink | 上游通用符号链接 | `e327af97a57bb00560e990938e9b73c09d0630d9` | 按依赖 | 旧上游只读参考；新 frame 契约以 `sentry_description` 为准 |
| `src/loam_interface` | 上游目录 → 2026-09-08 fork | 真源码 | `e327af97a57bb00560e990938e9b73c09d0630d9`（另存实际文件哈希） | 按依赖 | 在本仓维护；保留变换和时间语义，禁止回写上游 |
| `src/terrain_analysis` | `ITL_SentryUpstream/src/pb2025_sentry_nav/terrain_analysis` symlink | 上游通用符号链接 | `e327af97a57bb00560e990938e9b73c09d0630d9` | 按依赖 | 旧上游只读参考；调参优先走 terrain profile |
| `src/terrain_analysis_ext` | 上游目录 → 2026-09-08 fork | 真源码 | `e327af97a57bb00560e990938e9b73c09d0630d9`（另存实际文件哈希） | 按依赖 | 在本仓维护近场新鲜度边界；参数区分建图和导航用途 |
| `src/pointcloud_to_laserscan` | `ITL_SentryUpstream/src/pb2025_sentry_nav/pointcloud_to_laserscan` symlink | 上游通用符号链接 | `e327af97a57bb00560e990938e9b73c09d0630d9` | 按依赖 | 旧上游只读参考；仅用于二维栅格建图输入转换 |

## opt-in 包默认排除原因

- `src/sentry_diagnostics/COLCON_IGNORE` — 监控/审计/降级触发器，S5 起按 `enable_diagnostics:=true` 显式启用
- `src/sentry_odin_overlay/COLCON_IGNORE` — Odin O1 SDK 依赖封闭在此包，按 `odin1_dual.launch.py` 或 standalone opt-in 流程显式启用

## sentry_decision 过渡依赖图

- 直接依赖：`rclcpp`、`rclcpp_action`、`rclcpp_components`、`std_msgs`、`geometry_msgs`、`nav2_msgs`、`example_interfaces`、`autoaim_msgs`、`tf2`
- 组件入口：`launch/sentry_decision_launch.py` 生成 `sentry_decision_node`，从 `config/*/decision.yaml` 读取模式参数
- 过渡说明：当前仅记录旧 `sentry_decision` 依赖图和启动入口，**不新增** `sentry_decision_interface`
- 作用域：`sentry_bringup` 仅暴露 `start_legacy_decision` 阶段 1 开关；S6 阶段由新 `sentry_bt` 包重写

## 历史变更记录

- 2026-09-08：落地 `sentry_odin_overlay` 的 Odin1 mode 0/2 opt-in child launch、消息契约适配和只读 TF/health 监视；保持 `COLCON_IGNORE`、主链唯一 `map → odom` owner，不向 Nav2 注入未经外参验证的 Odin 点云。


- 2026-09-06：新车 Mid360 当前 preset 从历史粗估 `inverted_580` 收敛为 `inverted_520`；`sentry_sensor_pipeline` 增加显式 rosbag QoS 配置和只读 `verify_real_sensor_bag`，用于首次上电时在 Point-LIO/terrain/SLAM 之前检查原始静止证据。该工具不替代 xy、yaw 或随动关系的机械确认，当前只有软件/合成 bag 证据。

- 2026-05-15：S1 阶段从 `sentry_nav_ws` + `sisyphus_nav_ws` 迁入本仓；淘汰 `sentry_nav2`；Messages hash 升级到 `eda7d88c`
- 2026-05-17：S2.B 把 `small_gicp_relocalization` 从上游通用 symlink 升级为本仓真源码（fork 自 `e327af97`），原因：S2.B.3 需要改源码修复 P0 时间戳红线（让 publishTransform 的 TF stamp 追 last_scan_time_，与 Point-LIO odom 同源），symlink 只读不可改
- 2026-05-20：S2.F.0 现场实测发现两处缺漏，纯软件补丁（不动 symlink）：
  - **competition.launch.py 漏启动 livox driver**：S2.D 注释提及但代码未启动。补 `IncludeLaunchDescription` 启动 livox_ros_driver2，sensor_pipeline 前置。
  - **现场雷达 IP 是 192.168.1.3 不是出厂 .146**：pb2025 上游有 `MID360_config_local.json` 但仅作参考。新增本仓自有 livox config `src/sentry_sensor_pipeline/config/mid360_livox.json`（lidar IP=.3，host IP=.50 适配本 NUC enp114s0 网卡）+ `launch/livox_driver.launch.py`（frame_id=mid360_frame 对齐 sentry_description URDF）。本仓 livox driver 启动**不依赖**上游 _local.json
  - `sentry_sensor_pipeline/CMakeLists.txt` 追加 `install(DIRECTORY config ...)`；`package.xml` 追加 `<exec_depend>livox_ros_driver2</exec_depend>`
- 2026-07-07：S2.F.1 把 `pb_nav2_plugins` 从上游通用 symlink 升级为本仓真源码（fork 自 `e327af97`），原因：NUC mock 暴露上游 costmap 插件库名 `layers` 安装为 `liblayers.so`，会与 Nav2 自身库冲突并触发 `dlopen undefined symbol`；本仓 fork 改为唯一库名 `pb_nav2_costmap_layers`
- 2026-07-17：第一版纯 Point-LIO + 手摆导航采用预建二维栅格图，新增上游 `pointcloud_to_laserscan` symlink，供 terrain 点云转换为 slam_toolbox 的 LaserScan 输入。
- 2026-07-26：把 `point_lio` 从上游通用 symlink 升级为本仓真源码（fork 自 `e327af97`），原因：审查发现 `src/laserMapping.cpp` 对全局 `crossmat_list`/`pbody_list` 只 `reserve()` 就用 `operator[]` 写入，是标准越界 UB（Release 下可致偶发崩溃或静默内存破坏），symlink 只读不可改。fork 中改为 `resize()`，并剔除上游遗留的 43 MB `PCD/*.pcd` 运行产物（保留空目录，代码用它作运行时写出路径）。
- 2026-08-31：**红线 1 收窄，并登记计划包 `referee_driver`。** 原因不是有人违规，是**协议改了架构而红线停在旧口径**：`SERIAL_PROTOCOL.md §1.2` 把裁判系统从"经电控透传（`0xCF RefereeRaw`）"改成"直连上位机"之后，第二个串口 owner 成了协议要求的结果，而红线仍写「比赛主链只有一个串口 owner」，`ARCHITECTURE.md §8.1`、`docs/CLAUDE.md` 与本文三处都零提及 `referee_driver` / `/dev/referee`。收窄后的口径是「**每条物理链路恰好一个 owner，业务节点不碰串口**」——实质不变，字面放宽。链路表见 `ARCHITECTURE.md §8.1`；一致性由 `sentry_bridge/test/protocol_doc_drift_test.py` 的红线守卫强制（协议里有 §1.2 而三处文档没登记就红）。
- 2026-07-26（晚间）：新增本仓自有包 `sentry_simulation`（Ignition Gazebo / gz-sim 6）。动机：暑假无实车，而 costmap 高度门错位这类缺陷只在"点云真实存在且几何正确"时才暴露（频率级、存在性级检查全部通过）。设计约束：仿真 SDF 的 mid360 安装位姿与 `sentry_description/urdf/sentry.urdf.xacro` 逐字一致并由 `test_sim_geometry_matches_urdf.py` 强制——上游 pb2025 的同名模型 IMU 离地 0.3806 m 而本仓实车是 0.49690 m，沿用会让仿真结论迁移不到实车。不复用上游 `rmoss_gz_plugins` 的自定义插件（只用 Ignition 自带 `mecanum-drive-system`），不建模云台 pitch/装甲板/发射机构。另新增 `sisyphus_nav/config/nav2_params_simulation.yaml` 与 `sentry_localization/config/point_lio_mid360_simulation.yaml`，均由实车配置派生且由测试逐键断言"除白名单项外完全一致"。
