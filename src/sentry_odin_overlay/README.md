# Optional Odin1 integration for SentryNav

This package is deliberately excluded by `COLCON_IGNORE` in the normal workspace.
Build a staging copy for Odin sessions, leaving the repository copy ignored; the
reproducible command is in `ITL_SentryNav/docs/guide/08-Odin1-可选副链.md`.
The external `odin_ros_driver` package must be built and sourced before the
staging overlay. This package never copies the SDK or driver libraries.

## Scope

- `odin1_overlay.launch.py` starts the external `odin_ros_driver` mode 0 or mode 2
  launch in a separate `ros2 launch` child process.
- `odin1_sensor_adapter.py` republishes Odin messages under `/sensor/odin/*`,
  preserving the input header, frame, and measurement timestamp. It rejects
  unexpected frames, invalid timestamps, and timestamp regressions before output.
- `odin1_tf_monitor.py` observes the driver's raw `/tf` and `/tf_static` edges and
  publishes health/status diagnostics. It never republishes or inverts TF.
- `odin1_dual.launch.py` starts the existing Mid360 competition chain together
  with the optional Odin sidecar. Missing or exited Odin is reported as degraded
  while the Mid360 chain remains alive.

The driver remains the source of truth for device parameters and SDK behavior:
`config_file` defaults to `odin_ros_driver/config/control_odom.yaml` or
`control_relocalization.yaml`. Do not copy the SDK or its YAML into this package.

## Safety boundary

The raw driver frames remain `odin1_map`, `odin1_odom`, `odin1_imu`,
`odin1_lidar`, and `odin1_camera`. Normal topic remapping is not used to rename
message frames. The adapter does not publish `map -> odom`, `odom ->
fake_yaw_base`, or any other main-tree edge.

Odin point clouds are observable at `/sensor/odin/cloud` and
`/sensor/odin/cloud_slam`, but are not connected to Nav2 costmaps by this first
integration. An Odin-to-vehicle extrinsic and moving-data validation are still
required before that connection is safe.

Mode 2 exposes the raw `odin1_odom -> odin1_map` edge for observation only. The
payload direction is not inverted here and no normalized main-tree TF is emitted.

## Fallback behavior

The dual launch uses a non-required Odin child. If the external package is not
available, the device is unplugged, or the child exits, the adapter/TF health
reports the fault and the existing Mid360/Point-LIO launch is not shut down.
The standalone overlay launch is strict by default and fails when the external
package is absent, which prevents a bench operator from mistaking an empty Odin
session for a valid run.

See the project Odin guide under `ITL_SentryNav/docs/guide/` for source order,
opt-in build, launch, and synthetic-message verification steps.
