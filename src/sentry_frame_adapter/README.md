# sentry_frame_adapter

`sentry_frame_adapter` owns the phase-1 runtime frame and velocity semantic boundary between Nav2 and the sentry bridge.

## Runtime nodes

- `frame_publisher_node` publishes the runtime `fake_yaw_base -> big_yaw_link` TF. The default transform is yaw `0.0` rad with `z_offset_m=0.20`, matching the model joint location while keeping runtime ownership in this package.
- `twist_transformer_node` converts Nav2 linear velocity from `fake_yaw_base` semantics into `big_yaw_link` semantics and publishes the bridge-facing `cmd_vel`.
- `safety_gate_node` 消费四路 health/status，做最终速度许可（详见下文专节）。

## `twist_transformer_node` inputs

- `cmd_vel_nav2_result` (`geometry_msgs/msg/Twist`): Nav2 velocity in `fake_yaw_base` semantics. `angular.z` is always discarded.
- `cmd_spin` (`std_msgs/msg/Float64`): explicit output spin command in rad/s. This is the only source of `cmd_vel.angular.z`.
- `serial/gimbal_joint_state` (`sensor_msgs/msg/JointState`): yaw source. The node first looks for `big_yaw_joint`; if unavailable it uses the first available `position` value as the stage-1 adapter assumption.
- `local_plan` (`nav_msgs/msg/Path`): controller heartbeat. Any received path marks the controller signal fresh.

## Outputs and degraded behavior

- `cmd_vel` (`geometry_msgs/msg/Twist`): velocity in `big_yaw_link` semantics for `sentry_bridge`.
- `sentry_frame_adapter/status` (`sentry_interfaces/msg/TfContractStatus`): minimal health status for the frame adapter contract.
- If `serial/gimbal_joint_state` is missing or stale for more than `200 ms`, `cmd_vel` is a zero twist and status is degraded.
- If `local_plan` is missing or stale for more than `500 ms`, `cmd_vel` is a zero twist.
- If `cmd_spin` is stale, spin is treated as `0 rad/s`.
- If `cmd_vel_nav2_result` is stale, linear velocity is treated as `0 m/s`.

## `safety_gate_node` — 最终速度许可门

四路 health/status 的第一个消费者。在它落地之前那四路话题全仓零订阅，健康信号不参与
任何速度决策（实证危害：`localization.launch.py` 缺 `use_sim_time` 让
`/localization/status` 恒 degraded，长期无人发现）。

**位置必须在 `cmd_vel_adapter` 之后。** adapter 是 `/cmd_spin` 的汇入点；门放在它之前
的话，自旋注入的 `angular.z` 会绕过门。红线 4 不受影响：本节点只做零/透传，不做任何
坐标旋转。

输入 `cmd_vel_in`，输出 `cmd_vel_out`，另发 `safety_gate/status`
（`sentry_interfaces/msg/SensorHealth`）。四路源各有 `require_*` 开关：
`require_bridge_status` 默认 `false`（仿真链没有 `sentry_bridge`，要求它会让门永久拒绝），
**实车入口应传 `true`**。

三条容易被忽略的语义：

- **发布者静默 = 拒绝。** 崩溃的节点不会发 `healthy=false`，它什么都不发。只看消息内容
  的门会在最危险的情况下失效开放（fail open），所以判据是"到达间隔超过
  `health_timeout_s` 即拒绝"。用**到达时刻**而非 header 戳：这里判的是"发布者还活着吗"，
  而 header 戳按红线 7 继承自更早的传感器数据。
- **`cmd_vel_stale` 不算故障。** 未导航时 Nav2 本就不发速度，adapter 如实报 stale。
  把它算故障会让门在"一切正常但还没下发目标"时拒绝，而 `recovery_hold_s` 又会吞掉
  第一段速度。真正要拦的是 TF 缺失/过期。
- **恢复需连续健康 `recovery_hold_s`。** 健康信号在故障边界会抖动，没有保持时间的门会
  跟着抖，把速度切成断续脉冲 —— 那比干脆停住更危险。

`enabled:=false` 为显式旁通（仅用于对照实验），此时仍照常发布状态，所以"门被关掉了"
本身是可观测的。

## Non-responsibilities

This package does not implement serial protocol handling, Nav2 planning, localization, chassis or swerve kinematics, wheel decomposition, sensor processing, or bridge-side speed rotation. It does not use `base_link` as a runtime dependency or primary base frame.
