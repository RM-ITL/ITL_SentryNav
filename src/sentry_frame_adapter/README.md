# sentry_frame_adapter

`sentry_frame_adapter` owns the phase-1 runtime frame and velocity semantic boundary between Nav2 and the sentry bridge.

## Runtime nodes

- `frame_publisher_node` publishes the runtime `fake_yaw_base -> big_yaw_link` TF. The default transform is yaw `0.0` rad with `z_offset_m=0.20`, matching the model joint location while keeping runtime ownership in this package.
- `twist_transformer_node` converts Nav2 linear velocity from `fake_yaw_base` semantics into `big_yaw_link` semantics and publishes the bridge-facing `cmd_vel`.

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

## Non-responsibilities

This package does not implement serial protocol handling, Nav2 planning, localization, chassis or swerve kinematics, wheel decomposition, sensor processing, or bridge-side speed rotation. It does not use `base_link` as a runtime dependency or primary base frame.
