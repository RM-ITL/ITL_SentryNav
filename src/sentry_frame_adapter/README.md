# sentry_frame_adapter

本包维护导航速度从 `fake_yaw_base` 到 `big_yaw_link` 的转换与最终许可。
正式入口使用 `cmd_vel_adapter_node` 和 `safety_gate_node`；动态定位 TF 的 owner 是
`sentry_localization/pose_adapter`。

## 正式速度链

`/cmd_vel_nav2_result` → `cmd_vel_adapter` → `/cmd_vel_gated` → `safety_gate` → `/cmd_vel`。

`cmd_vel_adapter` 用 `fake_yaw_base ← big_yaw_link` 的最新 TF，将平移速度乘以逆向平面旋转。
Nav2 的 `angular.z` 被丢弃，自旋仅来自 `/cmd_spin`。命令或 TF 过期时输出零速；自旋输入
单独过期时只取消自旋。competition 的命令超时为 0.2 s，独立子入口默认为 0.5 s。

## 最终速度许可

许可门位于适配器之后，因此同时覆盖 Nav2 控制器、恢复行为和独立自旋。它不做坐标旋转。

- 检查传感器、定位、坐标转换和 bridge 四路健康状态；必需发布者消失时同样拒绝许可。
- 正式导航与完整仿真还要求 `/terrain_map`、`/terrain_map_ext`。点云必须使用 `odom`，
  接收年龄与来源戳年龄都不超过 `terrain_timeout_s=0.3`；未来戳、冻结戳和错误 frame 均拒绝。
  独立运动/串口台架的子入口 `require_terrain` 默认 false，正式入口显式开启。
- 无首个 Goal 时 `cmd_vel_stale` 是正常等待状态，但此时仍输出零速、状态为不许可。
  新命令、TF、健康与地形均正常后，连续保持 `recovery_hold_s=0.5` 才重新放行。
- `max_planar_speed_mps` 按平移模长限幅并保留方向；`max_angular_speed_radps` 限制自旋绝对值。
  `-1` 表示不附加上限，`0` 表示禁止相应运动。competition 的 `legacy_nav_validation=true`
  将末级平移模长限制为 0.35 m/s，并禁止自旋；它仍使用 wire v3。
- `enabled=false` 仅跳过健康许可；过期/非有限命令和速度上限仍生效。
- `startup_inhibit=true` 强制末级零速，包括健康旁通情形。新车入口在实际栈启动后做只读预检，
  通过后才把该参数设为 false；解除保持后仍逐周期执行所有健康、地形与速度条件。
  保持期间诊断加 `startup_inhibit:` 前缀并保留真实故障原因，普通预检不会把保持状态当通过。

输出状态在 `/safety_gate/status`。如 `terrain_map:stale` 表示来源过期，
`recovery_hold` 表示恢复等待，`speed_limited:ok` 表示健康正常但速度被限幅。
新鲜点云只证明来源持续工作，不证明障碍几何、实际制动或舵轮响应已验收。

## 历史节点

`frame_publisher_node`、`twist_transformer_node` 与依赖 `local_plan`、
`serial/gimbal_joint_state` 的旧路径保留作隔离兼容用途，不属于 competition 主链。
不要将它们与 `pose_adapter` 混用，以免增加动态 TF owner。

## 验证与边界

角度转换、超时、ROS 时钟回拨和健康决策有包级测试；`safety_gate_node_readiness_test.cpp`
使用真实节点验证地形断流、冻结、未来戳、错误 frame、恢复和末级限速。
本包不实现串口协议、舵轮运动学、轮组控制、速度平滑或定位。
完整运行命令见项目 `docs/guide/`。

`safety_gate.enabled` 是构造期只读参数：通过启动参数选择模式，运行时 set_parameter 会明确拒绝。
`startup_inhibit` 仍支持运行时解除/设置，并继续受全部其它门禁约束。独立 PTY 验证通过重启其自有
节点选择旁通，检查整个窗口的 BYPASS 位；`verify_safety_chain.py --profile first_trial` 使用
0.2 s 命令超时与零自旋许可。该变化没有新增生产热旁通路径。
