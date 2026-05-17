# sentry_localization

`sentry_localization` defines the phase-1 localization and relocalization contract between the standardized Mid360 stream and Nav2. The current package is a pure/mock contract package and does not implement LIO, ICP, AMCL, EKF, or a map server.

## Inputs

- `sentry_sensor_pipeline/mid360/points` (`sensor_msgs/msg/PointCloud2`): the only phase-1 sensor stream accepted for localization input.
- `sentry_sensor_pipeline/mid360/health` (`sentry_interfaces/msg/SensorHealth`): upstream Mid360 health. Missing or degraded Mid360 health makes localization degraded.
- Map availability: the localization implementation boundary is responsible for loading the selected map before reporting healthy localization.
- Initial pose or relocalization request: the boundary accepts initial pose and relocalization events, but this package only models their required presence.
- Required TF/extrinsics: `mid360_frame -> big_yaw_link` and the odometry/base contract must be available before localization is healthy.

## Outputs

- `map -> odom`: uniquely owned by `sentry_localization` for phase 1.
- `odom -> fake_yaw_base`: localization/odometry contract output consumed upstream by Nav2.
- `sentry_localization/health` (`sentry_interfaces/msg/SensorHealth`): reports the localization contract as healthy or degraded.

## Degraded behavior

- Missing or degraded Mid360 input yields `mid360 stream missing or degraded`.
- Missing required TF/extrinsics yields `localization required tf or extrinsics missing`.
- Missing map availability yields `localization map missing`.
- Missing initial pose yields `localization initial pose missing`.
- Healthy Mid360, map, initial pose, and required TF/extrinsics produce a healthy localization contract.

## Non-responsibilities

- Does not own sensor drivers, Mid360 normalization, Odin integration, serial bridge behavior, Nav2 planning/control, gimbal control, or decision logic.
- Does not publish or model `fake_yaw_base -> big_yaw_link`; that runtime transform belongs to `sentry_frame_adapter`.
- Does not depend on `sentry_nav2`, `sentry_bridge`, legacy `Messages`, Nav2 packages, serial packages, Livox/Odin SDKs, or PCL-heavy libraries.
