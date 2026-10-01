# sentry_interfaces

- 输入：上游任务/状态接口定义。
- 输出：仅承载 `ITL_SentryNav` 阶段 1 的补充消息接口真源。
- 已定义：`BridgeStatus.msg`、`SensorHealth.msg`、`NavGoalCmd.msg`、`SpeedDiagnostic.msg`、`TfContractStatus.msg`、`HealthState.msg`。
- `HealthState` 是随原状态话题追加 `/state` 发布的结构化原因位伴随消息，旧消息序列化不变；原因位、源掩码与兼容规则见 `HEALTH_STATE.md`，公共构造函数在 `include/sentry_interfaces/health_state.hpp`。
- 不得负责：不得负责运行节点、导航策略、串口实现，且不复制旧共享 `Messages` 包中的 `SentryCmd`、`GimbalCmd`、`GimbalState`。
