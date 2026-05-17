# sentry_bridge

`sentry_bridge` is the phase-1 competition serial boundary for `ITL_SentryNav`.
It is the only package that may own the competition serial port, while the default
runtime stays in mock mode and does not open any device.

## Inputs

- `cmd_vel` (`geometry_msgs/msg/Twist`): bridge-facing velocity that already uses
  `big_yaw_link` semantics. This package consumes the command as-is.

## Outputs

- `sentry_bridge/status` (`sentry_interfaces/msg/BridgeStatus`): bridge mode,
  online state and degraded state.
- `serial/gimbal_joint_state` (`sensor_msgs/msg/JointState`): mock gimbal yaw
  feedback for the frame adapter contract.

## Parameters

- `use_serial` (default `false`): request real serial ownership. Real protocol I/O
  is disabled in this phase and is not opened by default.
- `mock_serial` (default `true`): publish bridge status and joint-state mock
  outputs without requiring serial hardware.
- `device_name` (default `/dev/ttyACM0`): reserved device path for a later real
  serial implementation.
- `status_rate_hz` (default `20.0`): mock status and joint-state publish rate.

## Non-responsibilities

- The bridge does not rotate `cmd_vel`; rotation from `fake_yaw_base` semantics to
  `big_yaw_link` semantics belongs to `sentry_frame_adapter`.
- The bridge does not compute swerve, wheel or chassis kinematics.
- The bridge does not subscribe `local_plan`.
- The bridge does not own Nav2, localization, frame transforms or autoaim logic.

## Compatibility

- `sentry_interfaces` owns new navigation-side bridge status contracts.
- Legacy `Messages` compatibility is kept through the existing `autoaim_msgs`
  package dependency only; old message definitions are not copied here.
