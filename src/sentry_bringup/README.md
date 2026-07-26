# sentry_bringup

## 二维栅格建图

`competition.launch.py slam:=true` 已接入真实建图链：Point-LIO/pose_adapter 提供纯里程计，terrain 点云转换为 LaserScan，slam_toolbox 生成 `/map`。该分支不启动 Nav2 控制链和 bridge，使用人工遥控完成采集。

```bash
ros2 launch sentry_bringup competition.launch.py slam:=true use_rviz:=false
ros2 run nav2_map_server map_saver_cli -f ~/corridor
```

地图 RViz 在操作手电脑单独执行 `./nav.sh local-rviz true`；NUC 不启动 GUI。

第一版导航默认 `localization_mode:=lio_only`、`use_static_map:=true`：map_server 提供静态拓扑，Point-LIO 提供定位，不启动 AMCL/GICP。

`sentry_bringup` is the launch composition package for the current `ITL_SentryNav` phase-1 navigation stack. It exposes the supported entrypoints and keeps runtime orchestration separate from package business logic.

## Boundary

- Owns: launch entrypoints, launch arguments, and simple node/package composition.
- Current default dependencies: `sentry_interfaces`, `sentry_description`, `sentry_frame_adapter`, `sentry_bridge`, and `sentry_sensor_pipeline`.
- Does not own: transforms, speed math, sensor processing, localization, Nav2 behavior, serial protocol logic, Odin integration, or decision business logic.
- `start_legacy_decision` is a phase-1 transition switch for the old symlinked `sentry_decision` binary only.
- Phase 1 does not fix legacy decision bugs; stage 2 owns the rewrite.

## Entrypoints

- `sim_nav.launch.py`: main mock dry-run entrypoint. It starts `robot_state_publisher`, `sentry_frame_adapter/frame_publisher_node`, `sentry_frame_adapter/twist_transformer_node`, and `sentry_bridge/sentry_bridge_node` in mock mode.
- `competition.launch.py`: competition contract entrypoint. It preserves `use_serial`, `use_odin`, `mock_serial`, and `start_legacy_decision`; legacy `sentry_decision` remains guarded and defaults off.
- `sensor_only.launch.py`: sensor-side entrypoint for frame and bridge feedback topics without requiring Odin SDKs or devices.

## Default arguments

- `use_serial:=false`: do not request physical serial ownership by default.
- `use_odin:=false`: do not start Odin by default.
- `mock_serial:=true`: keep bridge feedback in mock mode for safe dry-runs.
- `start_legacy_decision:=false`: available on `competition.launch.py` only; legacy decision is opt-in.

## Mock dry-run

Use the mock entrypoint for launch discovery and timeout-based verification:

```bash
ros2 launch sentry_bringup sim_nav.launch.py use_serial:=false use_odin:=false mock_serial:=true --show-args
timeout 20s ros2 launch sentry_bringup sim_nav.launch.py use_serial:=false use_odin:=false mock_serial:=true
```

The dry-run is expected to expose `/tf` from `robot_state_publisher` and `frame_publisher_node`, bridge-facing `cmd_vel` from `twist_transformer_node`, and the `sentry_bridge` node with mock serial status/joint-state outputs. No real serial port or Odin process is started by these defaults.

## No Odin default

This package has no dependency on Odin SDKs, Odin devices, `sentry_odin_overlay`, or optional diagnostics overlays. `use_odin` is an explicit launch contract switch only until a separate Odin overlay is intentionally enabled outside the default build.
