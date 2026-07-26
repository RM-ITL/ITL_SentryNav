# sentry_localization

该包编排 Point-LIO、`pose_adapter` 与可选的 small_gicp 重定位，向 Nav2 提供唯一的定位 TF 主链。

## 当前输入

- Point-LIO 点云：`/livox/lidar`（`livox_ros_driver2/CustomMsg`）。
- Point-LIO IMU：`/sensor/mid360/imu`（边界层规范化为 `mid360_imu_frame`）。
- `pose_adapter`：`/aft_mapped_to_init`（`nav_msgs/msg/Odometry`），消息标签必须为 `camera_init -> body`。
- 重定位模式：`/cloud_registered` 和对应 PCD；`lio_only` 模式不需要 PCD。

## 当前输出和 owner

- `map -> odom`：small_gicp（`relocalization`）或恒等静态发布器（`lio_only`），二选一。
- `odom -> fake_yaw_base`、`fake_yaw_base -> big_yaw_link`：`pose_adapter`。
- `/odom`：Nav2 使用的 `fake_yaw_base` 里程计。
- `/localization/status`：输入超时、外参不可用或消息标签不匹配时 degraded。

Point-LIO 原生 TF 已关闭。`camera_init/body` 是消息边界标签，不是主 TF 树中的真实边；严格数学与物理 frame 定义见 `docs/reference/COORDINATE_TF_CONTRACT.md`。

## 第一版二维地图约定

第一版正式导航采用“固定手摆 + Point-LIO 纯里程计 + 预建二维栅格图”，不依赖 GICP：

- 建图和导航启动时必须复现同一大 yaw 轴心位置与云台编码器零位；
- `map -> odom` 恒等，由 `lio_only` 发布；
- slam_toolbox 只把 `/mapping/scan` 栅格化，不发布 TF、不做 scan matching/回环修正；
- 导航时 map_server 加载 `maps/<mode>/<world>.yaml`，不启动 AMCL；
- PCD 仅为未来 GICP 重定位预留，不属于第一版建图产物。

建图启动：

```bash
ros2 launch sentry_bringup competition.launch.py \
  world:=corridor mode:=reality slam:=true use_rviz:=false
```

操作手电脑使用 `./nav.sh local-rviz true` 订阅 NUC 上的 `/map`。

LaserScan 二维切片参数位于 `config/mapping_projection.yaml`。实验室默认值为高度
`0.05–1.5m`、角分辨率 `1°`、距离 `0.4–6.0m`；修改 YAML 后重启建图即可生效。

固定云台、低速人工遥控覆盖场地，确认 RViz `/map` 无明显重影后保存：

```bash
ros2 run nav2_map_server map_saver_cli -f ~/corridor
```

导航启动（地图部署到 `maps/reality/corridor.{yaml,pgm}` 后）：

```bash
ros2 launch sentry_bringup competition.launch.py \
  world:=corridor mode:=reality slam:=false \
  localization_mode:=lio_only use_static_map:=true \
  start_terrain_obstacles:=true
```
