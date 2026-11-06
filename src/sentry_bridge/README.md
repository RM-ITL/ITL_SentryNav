# sentry_bridge

电控串口（`/dev/gimbal`）唯一 owner。可交付协议真源是本包
[PROTOCOL.md](PROTOCOL.md)，当前为 **wire v3 确认稿，待电控回签**。
相对历史 wire v2，B3 缩到 11 B，超时位改为当前状态，四个裁判兼容字段删除；当前 v3 草案的 B1 为 27 B（删除未使用的 `sample_ticks`）。
`competition.launch.py` 入口不变；v2/v3 是 wire 版本，不是 launch 架构名称。

本包是**字节级多路复用器，不是语义合并器**（协议 §2）：每个下行帧由唯一一个业务进程填满整帧，
bridge 不跨进程拼字段。业务输入超时只让对应帧改发禁用值，不停止周期发送。

## 两种模式

| 模式 | 启动方式 | 行为 |
|---|---|---|
| mock（**默认**） | 无需参数 | 不开串口，发零值上行话题，保证无硬件环境下链路可启动 |
| serial | `use_serial:=true mock_serial:=false device_name:=/dev/gimbal` | 真实收发，按本包 `PROTOCOL.md` 的 wire v3 编解码 |

真串口模式下 `BridgeStatus.online` 要求三件事同时成立：端口已打开、有效版本匹配的
`0xB3 LinkStatus` 新鲜、`proto_version` 未发生不匹配。任一不成立即 `online=false`。B3 的 `timeout_flags` 现在是**当前故障**，电控收到
对应合法新帧后清位。上位机分别保存当前快照、历史 OR 位和待人工确认位；后者使
`degraded=true`，不把仍在到达的 B3 心跳误报成 offline。

`~/reset_link_status` 只在端口已开、B3 新鲜、版本正确且当前故障全部为 0 时成功；
它清待确认位但不清 `history_timeout_flags`，也不发送电控复位命令。重连不能绕过待确认状态。
`BridgeStatus.diagnostic` 的 `current_timeout_flags` 表示当前快照，`history_timeout_flags`
表示本进程观测历史，原 `timeout_flags` / `invalid_timeout_flags` 表示已知/非法待确认位。
10 Hz B3 可能漏过已恢复的短故障，历史记录不是完整 MCU 事件日志。
实车 `gate_require_bridge` 默认 true，所以 offline 或 degraded 都会让安全门拒绝速度。

## 执行隔离与时间边界

- 串口读泵、A1/A2/A3 定时发送和重连属于同一互斥 callback group，显式交给独立的
  `SingleThreadedExecutor` 线程；物理端口仍只有一个 owner。
- ROS executor 使用两个线程：输入/参数/恢复服务在默认组，所有状态、反馈和延迟日志在另一个
  互斥组。发布阻塞不占用串口 executor，也不会同时占满两个 ROS worker。
- 共享命令、解析/链路状态与待发布样本由短临界区保护。**持锁时不调用 publish 或日志输出**；
  `/rosout` 也是 DDS 发布，串口错误日志必须先放入有界槽位，再由发布组输出；消息保留
  `event_ros_ns/event_steady_ns`，不能把延迟打印的时间当成故障发生时间。
- B1/B4 各只保留一个最新待发布样本，不积攒历史 FIFO。诊断中的 `ros_overwrite_b1/b4` 是
  被新样本替换的待发布计数，不是串口丢帧；`log_overwrite` 是每类日志槽位被覆盖的次数。
  B3 不经过这个合并缓存：每条合法 B3 都更新当前/历史/待确认位。
- 命令及 B2/B3 的接收年龄使用 **steady clock**，原来的 0.2/0.5 s 默认预算不变；
  `/clock` 暂停或墙钟调整不能让旧命令一直有效。ROS header 仍使用该帧的主机接收处理戳，
  不在实际发布时重新打戳。BridgeStatus 与伴随 HealthState 使用同一份完整快照。
- 重连清理命令/B2/待发布 B1/B4，保留 pending/history；已经进入 DDS 的发布不能撤回，
  延迟到达的消息仍带旧戳。Twist 诊断话题无 header，不能据此建立实时反馈闭环。

这项隔离不承诺硬实时：系统调度、共享锁的短暂争用、串口设备路径仍可能产生延迟。
读泵的字节/次数上限、单次写入 2 ms 预算、电控 watchdog 与正式安全门都保留。
它不证明 DDS 内部等待原因已经确定，也不等同实车修复验收或自瞄时序接入完成。

- 进程生命周期：bridge 忽略 SIGPIPE。`ros2 launch` 下子节点 stdout/stderr 是管道，launcher
  被强杀后下一次日志写入不得连带终止 bridge——孤儿 bridge 存活是会话清理按身份识别与回收的前提
  （P5 实测：修复前最坏情形约 2/3 概率随 launcher 静默消失）。

## 话题

### 下行输入（三个独立 owner）

| 话题 | 类型 | owner | → 帧 |
|---|---|---|---|
| `cmd_vel` | `geometry_msgs/Twist` | 导航（已过 safety_gate，`big_yaw_link` 语义） | `0xA1 ChassisCmd` |
| `gimbal/cmd` | `autoaim_msgs/GimbalCmd` | 自瞄 | `0xA2 GimbalCmd` |
| `decision/gimbal_permit`、`decision/fire_permit` | `std_msgs/Bool` | 决策 | `0xA3 DecisionCmd` |

> **三条下行帧都无条件按固定频率发送**，上游话题没数据时发零值/默认值，**绝不停发**（协议 §7.1.1）。
> 停发会被电控当成"bridge 挂了"从而超时 fail-closed，现场表现为"串口没通"。

### 上行输出

| 话题 | 类型 | ← 帧 |
|---|---|---|
| `gimbal/state` | `autoaim_msgs/GimbalState` | `0xB1` + `0xB2` |
| `serial/gimbal_joint_state` | `sensor_msgs/JointState` | `0xB4.yaw_odom`（⚠ 见下） |
| `chassis/state` | `geometry_msgs/Twist` | `0xB4`，**底盘系**原始值 |
| `chassis/feedback_gimbal_frame` | `geometry_msgs/Twist` | `0xB4` 反变换到云台系（⚠ 见下） |
| `sentry_bridge/status` | `sentry_interfaces/BridgeStatus` | 链路健康 + §9 计数器 |
| `sentry_bridge/status/state` | `sentry_interfaces/HealthState` | 同一判断的结构化原因位（mock 时置 `MOCK_LINK`） |

现场确认电控故障已消除后，清待确认位：
`ros2 service call /sentry_bridge/reset_link_status std_srvs/srv/Trigger "{}"`。
first-trial 与 nav.sh 不会自动调用；条件不满足时返回 `success: false` 并说明原因。

wire v3 不再发布 `sentry_cmd`（mock 也不发布）。裁判状态由未来独立的 `referee_driver`
提供；不要把旧决策与此 bridge 配成可用组合。

> ⚠ 本包是**电控**串口（`/dev/gimbal`，USB CDC）的唯一 owner，**不是"唯一的串口 owner"**。
> 裁判系统走另一条独立链路（`/dev/referee`，真 UART，协议 §1.2），owner 是 `referee_driver`
> （协议已定、代码未落地）。两者无耦合：不共享协议代码、不互相依赖、不读对方的设备节点。
> 红线现口径见 `docs/reference/ARCHITECTURE.md §8.1` 的链路表（2026-08-31 收窄）。

## ⚠ 两条边界

**1. `chassis/feedback_gimbal_frame` 不得进入实时控制链**（协议 §6.6.1 ③）

它只允许被诊断与决策消费者订阅。一旦 `cmd_vel_adapter` / `safety_gate` / Nav2 订阅了它，
就把编码器角引入了实时控制链，破坏 fake_yaw 架构刻意维持的"**导航链对底盘朝向无感知**"——
那是 `pose_adapter` 把 `fake_yaw_base` 锁在启动常量 `yaw_init` 上专门要达到的效果。
`sentry_bringup` 有静态检查守这条线
（`test_chassis_feedback_never_reaches_the_realtime_control_chain`）。

**2. `serial/gimbal_joint_state` 不是实车主链的一部分**

实车 `competition.launch.py` 跑的是从 TF 取角的 `cmd_vel_adapter_node`，那个角由
`pose_adapter` 从 LIO 位姿反推，**没有一个字节来自电控**。本话题只被仿真链的
`twist_transformer_node` 使用（`sim_nav.launch.py`）。改这个话题的值**不会**影响实车导航。

## 不负责

- 不旋转 `cmd_vel`：`fake_yaw_base` → `big_yaw_link` 的一级旋转属 `sentry_frame_adapter`；
  云台系 → 底盘系的二级旋转属**电控**（协议 §3.3）
- 不算舵轮/轮速/底盘运动学
- 不订阅 `local_plan`
- 不持有 Nav2、定位、TF、自瞄逻辑
- **不承载裁判系统数据**：裁判系统直连上位机，走独立的 `referee_driver`（协议 §1.2）

## 测试

```bash
colcon test --packages-select sentry_bridge
```

| 测试 | 覆盖 |
|---|---|
| `codec` | 每个包的整帧长度锁定（与协议 §5/§6 表格逐条对应）、编解码往返、CRC 覆盖范围、**CRC8 测试向量 + 与裁判系统反射式实现的不等价性** |
| `frame_parser` | 协议 §4.3 七步重同步规则的逐条负例：粘包、断包、截断、前置垃圾、CRC 失败、LEN 不符、滑窗只前进 1 字节、缓冲溢出 |
| `bridge_core` | 对端丢帧差分（含 uint16 回绕）、**对端计数器复位检测与基线重建**、许可位 fail-closed、坐标反变换互逆性与符号错检出 |
| `serial_port` | **真 pty 上的写路径**：合并、时间预算、"对端不取数"（stall）与"端口坏了"（硬错）的区分 |
| `serial_loopback` | **socat 伪 pty 端到端**：真实 fd 上的收发、速度闭环、坐标符号一致性、零丢帧、`0xA3` 持续发送 |
| `link_status` | 独立 DDS 域内真 PTY：11 B B3、旧帧拒绝、当前故障恢复、历史保留、复位拒绝条件、重连不能绕过确认 |
| `publish_isolation` | 自动 PTY + 测试专用发布阻塞库：关节/桥状态/自瞄/rosout 各阻塞 1 s，验证三路发送、命令超时、B3 锁存、最新值替换、接收戳及健康快照一致；暂停 ROS 时钟时命令/B2/B3 仍过期 |
| `protocol_doc_drift` | 包内交付协议必须存在，帧长/版本/CRC 黄金向量与实现一致；本地架构文档可选 |

`publish_isolation` 的注入库只在 BUILD_TESTING 下构建、不安装，CTest 将其路径传给测试；
`LD_PRELOAD` 仅设置在本次创建的 bridge 子进程。测试默认隔离域 89（可用
`SENTRY_PUBLISH_TEST_DOMAIN_ID` 覆盖），另加唯一命名空间和自动 PTY，绝不接受物理串口。
它占住真实发布调用的执行线程来检验隔离，不能代替现场 DDS 锁/网络根因的重现。

`combined_fault_test.py` 为显式运行的跨包安装态测试：first-trial adapter/gate/bridge 中阻塞桥状态发布，叠加命令断流、B3 断流、gate 退出和故障锁存，并验证迟到健康快照不会在持续故障下重新放行。
`thread_stress_test.py` 显式执行单核 CPU 争用、高频上行、RSS 采样与六次 PTY 重连，检查三路发送间隔、旧命令/许可清理和锁存保留。两者不加入默认包级 CTest：前者需要完整执行链安装，后者主动施加 CPU 负载；复验步骤见本地 guide/22。

`serial_loopback` 用 `test/fake_lower_computer.py` 作对端——一个说同一套协议的假下位机
（含 LEN/CRC8/滑窗重同步、§7.1 三条独立超时、`rx_count_*` 回报）。它也可以单独跑，把仿真链
从 mock 升级成"字节级与实车同构"：

```bash
socat -d -d pty,raw,echo=0,link=/tmp/ptyA pty,raw,echo=0,link=/tmp/ptyB &
python3 test/fake_lower_computer.py /tmp/ptyB --duration 60 &
ros2 run sentry_bridge sentry_bridge_node --ros-args \
  -p use_serial:=true -p mock_serial:=false -p device_name:=/tmp/ptyA
```

> 该判据隔离在 `ROS_DOMAIN_ID=77`（可用 `SENTRY_BRIDGE_TEST_DOMAIN_ID` 覆盖）。原因是它要往
> 裸话题 `cmd_vel` 上发速度，不隔离会串到并行运行的 `sentry_frame_adapter` 节点测试里去。

## 交电控前必须清零的待定项

协议 [PROTOCOL.md §10](PROTOCOL.md) 按“导航首轮必须”与“完整自瞄前”分组回签。
CRC8 仍沿用 MSB-first 占位实现，未经电控确认。

`protocol.hpp` 里当前是占位实现：MSB-first、`0x31` / `0xFF`。⚠ **它与裁判系统的 CRC8 不等价**
——裁判系统那套查表实现是反射式（LSB-first，等价多项式 `0x8C`）。同一输入 `A5 5A`：本实现
`0xAC`，裁判系统 `0x35`。

所以**光说"复用裁判系统实现"不算把这项定下来，位序必须一起说清**。电控回一句"我们就是用裁判
系统那套"，双方都会以为已经对齐，然后每一帧 CRC 失败，现场表现是"串口完全不通"。

对齐验证用协议 §4.4 的向量表（⚠ 别只拿空 payload 验，两种实现对空输入都返回初值 `0xFF`，
那是假通过）。改动时三处一起改：`protocol.hpp::crc8` → 协议 §4.4 表格 → `codec_test.cpp`
的向量用例；`protocol_doc_drift` 会按实现重算 §4.4 的表格，改漏了会红。
