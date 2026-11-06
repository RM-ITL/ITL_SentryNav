# 运行配置入口：按导航流水线维护

**本项目人工维护的运行配置统一在本目录。** 一级按功能，而不是 ROS 包组织；原生算法参数保留原生名称和结构。
`src/` 中的完整 Nav2、建图 terrain、Point-LIO 仿真 YAML、URDF/xacro 与 SDF 是生成物，不能作为第二套调参源。
地图/PCD/bag、测试世界与故障激励、第三方锁定源码及其示例不在此维护范围。代码中的直接启动后备值、算法常量、
协议编码和独立安全不变量不是日常调参入口；本次没有修改默认数值、TF/串口 owner 或执行接线。

## 先找行为，再找文件

下表路径相对本目录；每个功能文件的注释说明单位/用途。**集中存放不等于允许任意改动或热更新。**

| 要查/改什么 | 唯一维护位置 | 消费者 / 边界 |
|---|---|---|
| 三段共同命令超时 | `control/execution.yaml` | adapter、gate、bridge；主链 0.2 s；standalone 差异在 `profiles/standalone_frame.yaml`，为 0.5 s |
| 速度适配、门的频率/健康/恢复预算 | `control/frame_adapter.yaml`、`control/safety_gate.yaml` | 两节点各有独立语义，不把不同超时或频率强行合并 |
| 串口桥运行数值 | `communication/bridge.yaml` | sentry_bridge；物理 `/dev/gimbal` owner 和 wire 布局仍是代码契约 |
| 首轮限速、到点和进展判据 | `profiles/first_trial.yaml` | 当前模长/每轴默认 0.35 m/s、自旋 0；运行值由所选 YAML 决定，没有额外固定试车上限 |
| 选用 profile、启动/预检与准备预算 | `profiles/application.yaml` | tuning@5 显式引用；冻结后预检和启动事务消费同一份值 |
| 测量年龄、输入频率、健康窗口、输入话题 | `sensors/pipeline.yaml` | mid360_pipeline；时钟/真实与仿真输入模式由入口显式绑定 |
| Livox 发布设置 / MID360 IP | `sensors/livox_driver.yaml`、`sensors/mid360_livox.json` | 项目自有启动层与厂商 JSON；不修改锁定驱动的示例配置 |
| 录包 QoS | `sensors/recording/` | 原始传感器与导航录制工具；数据文件不是速度/安全许可 |
| Point-LIO 公共算法参数 | `localization/point_lio_mid360.yaml` | 实车完整参数；仿真也从此继承公共值 |
| Point-LIO 仿真差异 | `profiles/localization/point_lio_simulation.yaml` | 只存原有六项输入/单位/观测差异，生成完整仿真 YAML；不是实车标定 |
| 位姿接口与 LIO 超时 / 发散判断 | `localization/pose_adapter.yaml`、`localization/divergence.yaml` | pose_adapter；map/odom/base owner 不随意配置 |
| GICP 配准/发布/收敛 | `localization/relocalization.yaml` | first-trial 的 lio_only 不启动 GICP；改变数值不会启用节点 |
| near / 普通自车过滤 | `perception/self_filter_chassis_520_near.yaml`、`self_filter_chassis_520.yaml` | LiDAR 系有限圆柱，near 也删除带内真实低物；不是导航包络 |
| terrain 障碍/高程/衰减 | `perception/terrain.yaml` | 导航与建图同源；不是严格逐点 TTL |
| 代价地图 / 膨胀附加距离 | `perception/costmap.yaml`、`perception/inflation.yaml` | 两张 costmap；显式半径仍由入口提供，膨胀为 max(原值, 半径+padding) |
| MPPI / 到点与进展 checker | `control/controller.yaml` | 保留原插件、critic 与全部原生字段；首轮专用覆盖来自 profiles |
| Smac2D / 导航管理与 BT | `planning/planner.yaml`、`planning/navigation.yaml`、`planning/behavior_trees/` | Nav2 planner、BT navigator、waypoint/manager；不会增加未登记插件 |
| 恢复行为 / AMCL 备用段 | `control/recovery.yaml`、`localization/amcl.yaml` | 原生配置完整保留；文件存在不表示当前入口启用它 |
| Nav2 场景差异 | `profiles/nav2/` | static/rolling/simulation/legacy scan，只存覆盖差异 |
| 建图投影、有效扫描门、SLAM | `localization/mapping/` | mapping 不起 Nav2、adapter、gate、bridge；扫描门原默认为至少 3 条有效测距 |
| 名义几何、URDF / 仿真模型 | `robot/geometry.yaml`、`robot/description/`、`robot/simulation/` | 生成既有 xacro/SDF；名义模型不等于实测动态包络 |
| 仿真执行器 / 力控插件 | `control/simulation/` | 原 joint_timeout=0.5 s、max_accel=0（不限幅）、50 Hz；不是实车能力声明；命令超时仍共用上方源 |
| 仿真出生位姿/合成点时间/旧启动延时 | `profiles/simulation_runtime.yaml` | 已注册仿真启动链；计划冻结数据，延时不是就绪或安全证明 |
| DDS / Gazebo 桥接 / RViz | `communication/dds/`、`communication/simulation/`、`profiles/visualization/` | 回环 DDS 仅本机仿真使用，不成为实车网络默认 |
| Odin 可选链 | `sensors/odin1/`、`localization/odin1/` | 只集中维护源，仍 opt-in，不引入默认构建或主链依赖 |
| 机器连接 | `machines/nuc.json` | 运维工具使用；与 ROS 算法参数分开，读取该文件不表示连接远端 |

## 两份显式清单，不是一个巨大 YAML

- **`tuning.yaml`（tuning@5）**：明确引用逻辑功能文件、profile、resources 与 application 设置；入口不重复存数值。
  顺序是公共默认 → profile 祖先 → 当前 profile → 明确允许的离线覆盖。不扫描未登记文件，不按存在性 fallback。
- **`resources.yaml`**：唯一维护源到兼容 package-share 安装位置、Nav2 逻辑片段的映射；不保存参数数值。
  安装槽是代码契约，缺失/未知槽拒绝，不能借删除登记重新激活旧包内副本。
- Nav2 的 `common` 由定位、导航管理、控制器、代价地图、规划器、恢复行为六个互不重叠的文件合成。
  逻辑片段与旧原生接口仍为 `common/terrain/terrain_static/terrain_rolling/simulation/scan_legacy`：
  `terrain_static=common→terrain→terrain_static`，`terrain=common→terrain→terrain_rolling`，
  `simulation=common→terrain→simulation`，`scan_legacy=common→scan_legacy`。映射递归合并，列表整体替换。
- Point-LIO 仿真由公共源加六项输入/单位差异生成；当前运行准备保留 YAML 的 gyro bias 初始化值，tag 与输入模式由入口显式绑定。
  不独立维护第二份完整仿真配置。
- `sentry_config` 安装整个根配置树；各消费包安装所需原生副本/生成物。安装副本和 bundle 都不是人工维护源。
  `config_assets.py --check` 查源所有权，`config-check --installed` 核登记来源、生成物和安装副本。

## 日常修改怎样生效

1. 修改本目录中所选入口明确引用的唯一源，确认单位、消费者与是否启用。
2. 通过 `nav.sh first-trial` 或计划式 `planned_simulation` / `production_sim` 正常发起下一次启动。默认明确选择本工作区 `config/tuning.yaml`，也可显式选择 `--config FILE`（launch 使用 `config:=FILE`）。
3. 安装实现捕获本次数据，检查类型、真实表示与必要关系，生成独立冻结 bundle，再进入原启动保持/预检/参数与运行身份核对。后续阶段不重读源 YAML；旧 bundle 不随修改更新。

普通数据修改无需先手工 generate、build 或 params plan。错误或缺失直接拒绝，不回退旧安装值；实际限幅与故障检测仍按本次 YAML 执行。首次升级实现或修改 Python/C++/launch 后仍须正常构建与检查。

旧 `simulation_bringup.launch.py`、叶子 launch 和 recording wrapper 有安装工厂读取路径，不能把它们的全部兼容选项当作上述自动应用入口。只读 `params show` 默认是配置预览，完整采用值要查本次 plan。

## 工厂发布与构建检查

1. 更新要随软件发布的工厂数据；不要编辑 `install/`、bundle 或生成物。
2. 在仓库根执行 `./nav.sh params generate`，统一生成首轮覆盖、Nav2、建图 terrain、Point-LIO 仿真、URDF/xacro 和 SDF。
3. 执行 `./nav.sh params check` 与 `./nav.sh config-check --check`；按改动构建受影响包。
   首次布局升级须重建 **sentry_config、sentry_description、sentry_sensor_pipeline、sentry_localization、sisyphus_nav、sentry_simulation、sentry_bringup**。
   root config 随 sentry_config 安装；原生数据还须更新它的消费包；Odin 仍按独立 opt-in 流程。
4. source Humble → 本仓 install，执行 `./nav.sh config-check --check --installed`，再生成新计划并冷启动。
   本文不授权启动实车、解除保持或部署。

source preview 不等于安装态。正常构建/检查拒绝生成漂移；不通过手工同步两个 YAML 或修改安装文件消除差异。

## 显式数据与兼容边界

- 安装态五个完整 entry 支持所选配置。tuning@2/@3 单文件继续兼容；@4/@5 必须保留入口引用的全部文件。
  **不要只复制当前 tuning.yaml。** 可复制本目录到独立实验目录，再显式选择其中的 tuning.yaml。
- @5 显式引用完整资源与 application 数据图，只要求选中 profile 及其父链，不扫描旁边文件。@3/@4 的 `native.nav2_sources`、
  `native.localization_sources` 可声明原生完整片段/文件，未声明槽仍使用安装工厂源。
  旧格式中未声明的组件/设备/模型文件不会因放在旁边而自动覆盖安装。@5 不与旧 native 槽混用。
- 已知普通原生数值按声明类型、实际字段表示和算法关系校验，不再按旧三项 LIO/小型 Nav2 白名单审批。未知参数/插件/结构拒绝；声明槽必须被入口使用。
  MPPI 按 1.1.20 的 float32 与周期/shift 分支校验，不设置固定 .05 或最短 20/21；PCL 体素还检查 float32 倒数，Point-LIO 线数受真实 128 缓冲区限制。合法配置不代表性能或实车效果已验收。
  `common` 兼容输入可从已校验的安装 factory_sources/common.yaml 另存为实验文件；不能把六个功能文件之一冒充完整 common。
- 只改已支持的显式数据无需重建，但必须新计划、冷启动；错误/缺失不回退，冻结后不重读原显式文件。
  每份文件须为稳定普通文件、至多 1 MiB，@4 逻辑引用总量至多 16 MiB。`--set` 永远只是预览。
- application 的 profiles 明确选择各入口采用的 profile；@5 可选合法自定义场景，不必凑齐四个旧 profile。参数被后层覆盖时，plan 的来源链显示最终值；角速度调参不改变 /cmd_spin 接线。
- 旧七文件目录仅可显式 `params convert --legacy-root DIR --output FILE` 离线转换；旧 modules 不活动。
  现在的 profiles 由入口明确引用，**不是应当清除的旧安装残留**。
- tuning 格式、RunPlan schema 和 entry scope 分开：完整计划为 schema 2，新编译使用 `entry@4/readiness@2`，执行切片为 `execution@2`。
  旧 entry@1/@2/@3、execution@1 按冻结契约解释，不补今日默认；旧格式新编译使用当前数值规则。
  实现身份变化后旧 bundle 可只读解释/比较，不等于可以继续执行。

## 查询与安全

`params show/explain/diff/check` 是只读配置工具；`plan` 是入口检查，`explain --plan` 只读冻结记录；
只有显式 `capture` 查询 ROS。plan/explain 默认 stdout 仍是 JSON，`--format text` 才是人类摘要。
原生查询使用完整 `--role ROLE --node FQN --parameter NAME`，区分真实维护文件/行号/SHA 与消费产物。
旧 bundle 没有记录的来源不会从今天的文件补造；AMCL/GICP 未启用、inactive、策略不支持、未观察分别报告。

所有修改默认走冷启动，不因参数服务返回成功就宣称热更新生效。sensor 九项、pose 的 lio_timeout_s、
Point-LIO 既有三项及执行链构造期只读契约保持；startup_inhibit 仍是专用动态例外。
**配置有效、入口采用、运行参数/身份匹配、当前健康是不同结论。** 没有额外固定 0.35 数值审批；运行中仍检查健康、测量年龄、命令新鲜度和启动保持。
速度链仍为 adapter → `/cmd_vel_gated` → safety_gate → `/cmd_vel` → bridge，只旋转一次；near 与 TF/串口 owner 不变。

完整操作与验证边界在唯一 E/docs 的 guide/13、guide/23；此处负责“去哪里维护”，不复制部署或实车操作授权。
