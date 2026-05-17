# sentry_sensor_pipeline

`sentry_sensor_pipeline` defines the primary Mid360 sensor path for `ITL_SentryNav`. It standardizes sensor streams before localization and Nav2 consume them.

## Boundary

- Owns: Mid360 raw input contract, timestamp checks, extrinsics availability checks, standardized point cloud and scan output contracts, and `SensorHealth` degraded semantics.
- Does not own: `map -> odom`, localization, LIO, ICP, AMCL, EKF, Nav2 planning, serial bridge logic, chassis control, gimbal control, or Odin device integration.
- Outputs standardized sensor topics only. Pose estimation and dynamic global transforms belong to future localization packages.

## Mid360 primary path

- Raw input topic: `mid360/points_raw` (`sensor_msgs/msg/PointCloud2`).
- Raw input frame: `mid360_frame`, mounted by `sentry_description` under `big_yaw_link`.
- Required input timestamp: the raw cloud header stamp is the measurement time and is preserved on normalized outputs.
- Required extrinsics: a valid `mid360_frame -> big_yaw_link` static transform must exist before consumers treat the stream as healthy.
- Standardized point cloud output: `sentry_sensor_pipeline/mid360/points` (`sensor_msgs/msg/PointCloud2`) in `big_yaw_link` semantics with the source measurement stamp.
- Standardized scan output: `sentry_sensor_pipeline/mid360/scan` (`sensor_msgs/msg/LaserScan`) in `big_yaw_link` semantics with the source measurement stamp.
- Health output: `sentry_sensor_pipeline/mid360/health` (`sentry_interfaces/msg/SensorHealth`) with `sensor_name=mid360`.

## Degraded behavior

- Valid sample: input is present, newer than `0.2 s`, has extrinsics, and has no timestamp anomaly; health is healthy and not degraded.
- Stale or absent stream: health is degraded with diagnostic `mid360 stream stale or absent`.
- Missing extrinsics: health is degraded with diagnostic `mid360 extrinsics missing`.
- Timestamp anomaly: health is degraded with diagnostic `mid360 timestamp anomaly`.

## Mock pipeline

The current package intentionally implements a small pure C++ mockable normalization library instead of binding to hardware. `normalizeMid360Sample()` accepts a `Mid360MockInput`, applies the contract checks above, returns normalized `PointCloud2` and `LaserScan` headers, and reuses `sentry_interfaces/msg/SensorHealth` for degraded semantics.

## Odin overlay

Odin support is optional. The default `sentry_sensor_pipeline` package has no Odin SDK dependency, no Odin device assumption, and no dependency on `sentry_odin_overlay`. Use `sentry_odin_overlay` only as an opt-in overlay when that package is explicitly unignored and configured outside the default build.
