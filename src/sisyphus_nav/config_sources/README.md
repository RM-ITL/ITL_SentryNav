# Nav2 参数维护源

ROS 运行时仍加载 `config/nav2_params*.yaml`。这里是开发时合成来源，不是 ROS 参数文件入口。

| 输出 profile | 合并顺序（右侧覆盖左侧） |
|---|---|
| terrain_static | common → terrain → terrain_static |
| terrain | common → terrain → terrain_rolling |
| simulation | common → terrain → simulation |
| scan_legacy | common → scan_legacy |

`common` 保存四种配置相同的叶值，`terrain` 保存三种地形配置的共用部分；场景文件只保留差异。
其中 `terrain` 的 loam_interface、terrain_analysis、terrain_analysis_ext 也是建图的维护源。
仓库工具 `scripts/config_contracts.py` 生成/核对 localization 的普通 mapping_terrain.yaml；
建图时钟仍由 launch 显式覆盖，不引入运行时跨文件继承。
映射递归合并，列表整项替换，标量覆盖；禁止重复键、非字符串键和映射/标量类型切换。YAML 字符串如 `off` 必须加引号。

开发工具为 `scripts/compose_nav2_params.py`：`--check` 比较包括类型在内的参数值；`--write` 仅重写变化的完整输出；`--profile` 展开指定场景，搭配 `--provenance` 显示每个叶值的来源。完整操作流程维护于 E/docs/guide。
已有输出注释保留；发生值变更时生成器写入标准 YAML。语义以这里为准，不能只修改生成文件。CI/包测试拒绝输出与来源不一致。

初始拆分与 main 2e9e995 的四个 profile 参数逐项/逐类型一致，未调整控制权重、碰撞半径、滤波或安全门。
`nav2_legacy_validation_overrides.yaml` 仍为独立的现场验证覆盖，不混入任何基础 profile。

运行时还会应用 launch 的 clock、robot_radius/inflation、legacy validation、地图/namespace 等覆盖；开发工具的展开不能冒充现场最终参数。最终值必须由录制器的参数快照核对。

场景选择仍为：显式 params_file → static map → simulation → terrain → legacy scan。static map 与仿真时钟可以同时使用，不能通过选择仿真 profile 撤掉已请求的地图。legacy scan 订阅主链不存在的 /scan，不应作为实车默认。

重要契约与已有注释继续见 config 的完整输出、包 README、E/docs/current/运行链路.md 和参数来源说明。控制器/地图膨胀尺度的待验证差异不在这次去重中修改。
