# sentry_interfaces

- 输入：上游任务/状态接口定义。
- 输出：仅承载 `ITL_SentryNav` 阶段 1 的补充消息接口真源。
- 已定义：`BridgeStatus.msg`、`SensorHealth.msg`、`NavGoalCmd.msg`、`SpeedDiagnostic.msg`、`TfContractStatus.msg`，以及近身点云的 `ObstacleCloudStatus`、`TerrainCloudStatus`、`TerrainConsumerStatus`、`ExpiringLaserScan`。
- `TerrainCloudStatus` 与 terrain 云精确同帧配对，`valid_until` 同时限制几何与地面证据。可选实验字段 `partial_output/unknown_bounds` 将无法解释的 odom 平面矩形原子绑定到该帧；它不会把 `ground_valid` 改成 true。只有显式启用并完整屏蔽矩形的 costmap 消费者可使用其余区域；现有导航门和严格建图继续拒绝。
- `terrain_coverage.hpp` 提供矩形格式和部分覆盖契约校验。消息布局变化后需同时重建 local/ext terrain、costmap 插件、sentry_frame_adapter 和 sentry_localization，不能混用旧安装二进制。
- 不得负责：不得负责运行节点、导航策略、串口实现，且不复制旧共享 `Messages` 包中的 `SentryCmd`、`GimbalCmd`、`GimbalState`。
