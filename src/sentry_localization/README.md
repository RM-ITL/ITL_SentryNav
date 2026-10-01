# sentry_localization

该包编排 Point-LIO、`pose_adapter` 与可选的 small_gicp 重定位，向 Nav2 提供唯一的定位 TF 主链。

`config/mapping_terrain.yaml` 保留普通 ROS 参数入口，其 loam/terrain 数值由
`sisyphus_nav/config_sources/terrain.yaml` 共同维护。仓库 `scripts/config_contracts.py`
核对/生成建图产物，构建拒绝漂移；运行时的时钟覆盖仍由 launch 完成。

## 当前输入

- Point-LIO 点云：`/sensor/mid360/lidar`（经 pipeline 校验的 `livox_ros_driver2/CustomMsg`）。
- Point-LIO IMU：`/sensor/mid360/imu`（边界层规范化为 `mid360_imu_frame`）。
- `pose_adapter`：`/aft_mapped_to_init`（`nav_msgs/msg/Odometry`），消息标签必须为 `camera_init -> body`。
- 重定位模式：`/cloud_registered` 和对应 PCD；`lio_only` 模式不需要 PCD。

离线回放需启动 pipeline 并回放原始 `/livox/lidar`、`/livox/lidar/pointcloud`、`/livox/imu`。
同时回放已记录的规范化输出会造成重复发布者。仿真使用 `/sensor/mid360/cloud` 的 PointCloud2。

## 当前输出和 owner

- `map -> odom`：small_gicp（`relocalization`）或恒等静态发布器（`lio_only`），二选一。
- `odom -> fake_yaw_base`、`fake_yaw_base -> big_yaw_link`：`pose_adapter`。
- `/odom`：Nav2 使用的 `fake_yaw_base` 里程计。
- `/localization/status`：输入超时、外参不可用、消息标签不匹配或 LIO 发散时 degraded。

`pose_adapter` 在任何派生输出前检查 LIO 位姿。绝对距离门从首帧起生效；
重复或小于 `1 ms` 的时间间隔会非锁存地丢弃当前帧，既不发布 `/odom` / 动态
TF，也不把该帧位置更新为下一帧的速度基线。完整阈值与复位语义见
`src/sentry_bringup/LAUNCH_ARGS.md`。

Point-LIO 原生 TF 已关闭。`camera_init/body` 是消息边界标签，不是主 TF 树中的真实边；严格数学与物理 frame 定义见 `docs/reference/COORDINATE_TF_CONTRACT.md`。

## 第一版二维地图约定

第一版正式导航采用“固定手摆 + Point-LIO 纯里程计 + 预建二维栅格图”，不依赖 GICP：

- 建图和导航启动时必须复现同一大 yaw 轴心位置与云台编码器零位；
- `map -> odom` 恒等，由 `lio_only` 发布；
- slam_toolbox 只把 `/mapping/scan` 栅格化，不发布 TF、不做 scan matching/回环修正；
- 导航时 map_server 加载 `maps/<mode>/<world>.yaml`，不启动 AMCL；
- PCD 仅为未来 GICP 重定位预留，不属于第一版建图产物。

建图与导航的完整现场流程（含健康门、闭合误差判据、地图检查与部署）见
`docs/guide/02-真车建图.md` 与 `docs/guide/03-真车导航.md`；launch 参数见
`src/sentry_bringup/LAUNCH_ARGS.md`。这里只记本包的约定：

- `slam:=true` 时 `world` **不生效**——该分支 include `mapping.launch.py`，启动
  lio-only `localization.launch.py` 提供 Point-LIO/pose_adapter TF，但不启动
  `sisyphus_bringup`、Nav2 或 bridge，没有任何环节读地图 stem。产物命名由
  `map_saver_cli -f` 决定。
- 导航时 `world` 必须是 `maps/<mode>/` 下**真实存在**的 stem，否则 `sisyphus_bringup`
  在 `start_map_server` 分支会 `RuntimeError` fail-fast 并提示 `./nav.sh deploy-map`。
  这是 2026-07-26 有意加的门禁——在此之前缺图会让 map_server 无法 activate、整个 Nav2
  lifecycle 静默卡住。仓内目前只有 `full_test_20260719`。

LaserScan 二维切片参数位于 `config/mapping_projection.yaml`。实验室默认值为高度
`0.05–0.65m`（使用 terrain 的 intensity 离地高度）、角分辨率 `1°`、距离 `0.4–6.0m`。
整车高度接近且不超过 0.60 m，0.65 m 包含 0.05 m 保守余量。`config/mapping_terrain.yaml`
是独立的普通参数文件，但取值由 `sisyphus_nav/config_sources/terrain.yaml` 生成，与导航 terrain
一致；近远场都保留高度 <0.65 m，不能只调整末级窗口。
SLAM 允许静止扫描按最高 5 Hz 入图，不再要求平移后才增加覆盖。
转换到 `fake_yaw_base` 后的 z 原点不等于地面，不能把它直接用于地面切片。
`mapping_projection.yaml` 可直接修改；NUC 用 `--symlink-install` 时无需重编译，本机复制安装需重新
构建本包，二者都必须停止并重新启动建图才能生效。`mapping_terrain.yaml` 不要手改：改共同来源后执行
`scripts/config_contracts.py --write-mapping`，构建期 `--mapping-check` 会拒绝漂移（因此本包只能在
整仓目录结构中构建）。调参对照表见本地文档 guide/02-真车建图.md 第 9 节。

倒置静止初始化已采用稳定的半周旋转参考，避免微小横向 IMU 噪声使重启后的初始 yaw
改变约 180°；重力仍不提供绝对航向。现场仍须复现起点和朝向，并使用修复后重建的地图。
