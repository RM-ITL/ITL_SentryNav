# pb_nav2_plugins

本仓 fork 提供全向退让行为 `BackUpFreeSpace` 和基于地形离地高度的 `IntensityVoxelLayer`。
当前参数由 `sisyphus_nav/config/` 维护；上游示例不作为本仓运行配置。

## BackUpFreeSpace

在代价地图中搜索连续可用方向，选择最长角度区间的中心。代价 >=253、未知格与地图外均不可用。
搜索没有有效通道时拒绝动作，不能将默认的 0 度当作结果。

方向先在代价地图坐标系中求出，再按机器人当前锁定航向转换为 `robot_base_frame` 下的速度。
每个执行周期按完整 `(vx, vy)` 预测运动并检查轮廓碰撞；原来的纵向预测不适用于横移。
新增障碍或 TF 失效会归零并结束动作，代价地图服务不可用时有限等待后失败。
运行时还检查碰撞检查器所用 costmap 的接收年龄、来源时间戳、frame 和基本结构，
防止发布者消失后继续使用缓存。此处监听 BehaviorServer 的 `costmap_topic`。

| 参数 | 默认值 | 含义 |
|---|---|---|
| `max_radius` | 1.0 m | 方向搜索距离，必须为有限正数 |
| `service_name` | `local_costmap/get_costmap` | 搜索使用的代价地图服务 |
| `visualize` | false | 是否发布搜索区域 Marker |
| `simulate_ahead_time` | 2.0 s | 碰撞预测时长，必须为有限正数 |
| `backup.costmap_timeout` | 1.0 s | 接收与来源时间上限；对应当前本地 costmap 的 2 Hz 发布 |

机器人轮廓来自 Nav2 的 footprint 发布者；本插件没有独立的 `robot_radius` 或 `free_threshold` 参数。
它不会实现舵轮转向动力学，也不限制实际制动距离。

## IntensityVoxelLayer

`intensity` 在本仓表示相对地面的高度，不能使用反射强度点云替代 terrain 输入。
`min_obstacle_intensity`、`max_obstacle_intensity` 属于层参数；
`expected_update_rate` 属于每个 observation source，单位为秒。
导航窗口与建图一致为 0.05–0.65 m，source 的最大更新间隔为 0.3 s。

层每次更新重建障碍，不参与普通清空代价地图恢复；`isClearable()` 为 false。
体素列最多 16 层，当前 `z_resolution=0.125` 对应 2 m 几何范围；该范围不代表所有高度都作为障碍。

## 验证

包级测试覆盖预测时长、无可用通道、航向转换、横移预测和跨越 -pi/pi 的通道。
`sentry_bringup/test/navigation_recovery_runtime_test.py` 用实际行为节点，在合成地图和
0°/90° 两种锁定航向下验证选路方向及新增障碍后的停止；它不证明实车碰撞余量。

## Acknowledgements

The Initial Developer of some parts of the repository (`BackUpFreeSpace`, `IntensityVoxelLayer`, `IntensityVoxelLayer`), which are copied from, derived from, or
inspired by @PolarisXQ [SCURM_SentryNavigation](https://github.com/PolarisXQ/SCURM_SentryNavigation/tree/master/nav2_plugins/behavior_ext_plugins), @ros-navigation [navigation2](https://github.com/ros-navigation).
All Rights Reserved.
