# sentry_bringup

## 二维栅格建图

`competition.launch.py slam:=true` 已接入真实建图链：Point-LIO/pose_adapter 提供纯里程计，terrain 点云转换为 LaserScan，slam_toolbox 生成 `/map`。该分支不启动 Nav2 控制链和 bridge，使用人工遥控完成采集。

```bash
ros2 launch sentry_bringup competition.launch.py slam:=true use_rviz:=false
ros2 run nav2_map_server map_saver_cli -f ~/<场地名>
```

`slam:=true` 时 `world` 不生效（该分支不启动 `sisyphus_bringup` 和 `localization`）；
产物命名由 `map_saver_cli -f` 决定，之后用 `./nav.sh export-map/deploy-map <场地名>` 部署。

地图 RViz 在操作手电脑单独执行 `./nav.sh local-rviz true`；NUC 不启动 GUI。

第一版导航默认 `localization_mode:=lio_only`、`use_static_map:=true`：map_server 提供静态拓扑，Point-LIO 提供定位，不启动 AMCL/GICP。完整现场流程见 `docs/current/二维栅格建图流程.md`。

`sentry_bringup` is the launch composition package for the current `ITL_SentryNav` phase-1 navigation stack. It exposes the supported entrypoints and keeps runtime orchestration separate from package business logic.

## Boundary

- Owns: launch entrypoints, launch arguments, and simple node/package composition.
- Current default dependencies (`package.xml`): `sentry_interfaces`, `sentry_description`,
  `sentry_frame_adapter`, `sentry_localization`, `sisyphus_nav`, `sentry_bridge`,
  `sentry_sensor_pipeline`, plus exec-only `slam_toolbox` / `pointcloud_to_laserscan` /
  `nav2_map_server`.
- Does not own: transforms, speed math, sensor processing, localization, Nav2 behavior, serial protocol logic, Odin integration, or decision business logic.
- `start_legacy_decision` is a phase-1 transition switch for the old symlinked `sentry_decision` binary only.
- Phase 1 does not fix legacy decision bugs; stage 2 owns the rewrite.

## Entrypoints

- **`competition.launch.py`: the only maintained entrypoint.** V1 main chain, 16 launch
  arguments. `slam:=false` (default) is the navigation chain: RSP → `cmd_vel_adapter` →
  livox driver → sensor pipeline → localization (Point-LIO + `pose_adapter`) →
  `sisyphus_bringup` (terrain obstacles + Nav2) → `sentry_bridge`. `slam:=true` switches to
  the 2D-grid mapping chain and starts neither Nav2 control nor the bridge.
- `mapping.launch.py`: the `slam:=true` branch, normally reached through
  `competition.launch.py` rather than directly.
- `sim_nav.launch.py`: **legacy** small mock entry. Starts only RSP +
  `frame_publisher_node` + `twist_transformer_node` + `sentry_bridge_node`. It does **not**
  start the livox driver, `mid360_pipeline`, localization or Nav2, and its two frame-adapter
  nodes are the pre-S2.5 path that the V1 main chain no longer uses. Not a dry-run entry for
  the current stack.
- `sensor_only.launch.py`: **legacy** frame/bridge-feedback entry (RSP +
  `frame_publisher_node` + `sentry_bridge_node`). Same caveat as above.

## Launch arguments (`competition.launch.py`)

Defaults are already on the safe side — the entrypoint runs with no arguments at all.

| Argument | Default | Note |
|---|---|---|
| `world` | `full_test_20260719` | Map stem under `sentry_localization/maps/<mode>/`. Must exist, or `sisyphus_bringup` fail-fasts. **No effect when `slam:=true`.** |
| `mode` | `reality` | Map subdirectory. |
| `slam` | `false` | `true` = 2D mapping chain, no Nav2/bridge. |
| `use_static_map` | `true` | Start a standalone `map_server`; AMCL is never started. |
| `localization_mode` | `lio_only` | Identity static `map->odom`. `relocalization` = small_gicp + PCD. |
| `start_terrain_obstacles` | `true` | Real obstacle chain. `false` falls back to the `/scan` profile, which has **no obstacle input on this robot**. |
| `use_serial` / `mock_serial` | `false` / `true` | Bridge stays mock; real serial I/O is not implemented yet. |
| `start_bridge` | `true` | Set `false` only when an isolated legacy bridge owns the serial port. |
| `cmd_vel_output_topic` | `/cmd_vel` | Remapped to `/validation/...` for legacy-board testing. |
| `legacy_nav_validation` | `false` | XY-only goal checker + low-speed MPPI overrides. |
| `nav2_params_file` | `""` | Empty lets `sisyphus_bringup` pick its profile. |
| `use_rviz` | `true` | Set `false` on the NUC; use `./nav.sh local-rviz true` on the operator laptop. |
| `start_legacy_decision` | `false` | Also starts `cmd_spin_bridge` for the type/rate conversion. |
| `livox_topic` | `/livox/lidar/pointcloud` | PointCloud2 side output used for health/normalisation. |
| `use_odin` | `false` | **Declared but never read** — it is a written-down contract that Odin is not in the default graph (`sentry_odin_overlay` is `COLCON_IGNORE`d), not a runtime switch. Passing `true` does nothing. |

## Verifying a launch without hardware

```bash
ros2 launch sentry_bringup competition.launch.py --show-args
```

For a real end-to-end run without a vehicle, use the Ignition simulation instead of the
legacy mock entries — it drives the same localization and Nav2 launches:

```bash
ros2 launch sentry_simulation simulation_bringup.launch.py
ros2 run sentry_simulation verify_height_gate
ros2 run sentry_simulation verify_nav_loop
```

## No Odin default

This package has no dependency on Odin SDKs, Odin devices, `sentry_odin_overlay`, or optional diagnostics overlays. `use_odin` is an explicit launch contract switch only until a separate Odin overlay is intentionally enabled outside the default build.
