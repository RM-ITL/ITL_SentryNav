# terrain_analysis_ext 本仓维护说明

2026-09-08 从 ITL_SentryUpstream 当前目录复制为本仓真源码，上游 HEAD 为 e327af97；实际来源文件哈希另存。原版权和许可证保留。

近场 terrain_map 现在保留来源时间和接收时间，并校验 odom frame。localTerrainMapTimeout 默认 0.3 s；测量时间差和节点 ROS 时钟下的接收年龄都必须在有效期内。缺失、过期、未来戳、错误 frame 时暂停整帧 terrain_map_ext，不能只删除近场后继续用远处射线更新地图。

节点 ROS 时钟用于接收年龄，兼容 use_sim_time 和低实时率回放。新鲜近场恢复后自动恢复发布，输出继续使用当前 registered scan 的测量时间。

建图采用 sentry_localization/config/mapping_terrain.yaml，按接近 0.60 m 的整车高度加 0.05 m 余量，近远场统一保留相对估计地面高度 <0.65 m。导航自己的 terrain 参数独立维护。

运行回归位于 sentry_bringup/test/mapping_pipeline_runtime_test.py，覆盖近远场高度、断流、未来戳、错误 frame、冻结戳和恢复。

filtered 分支使用当前完整配对细云做远场地面和障碍判断。完整 fine frame 没有远场输出点可以是合法结果；仍须通过远场支持检查及 local 数据/状态/成员截止检查，不能将缺失 fine frame 当作空远场。

实验参数 `mask_unknown_ground` 默认 false，只允许 strict filtered 组合。启用后，远场无法解释的观测格和 local 原子配对的 `unknown_bounds` 一并传入 ext 状态，取 local、远场地面、障碍及未知格证据的最早截止；`ground_valid` 仍为 false，`partial_output` 明确区分局部输出。只有显式启用 `allow_partial_terrain` 的 IntensityVoxelLayer 可消费，并把每个矩形按禁入格处理。导航门和严格建图仍拒绝这种部分覆盖，生产入口未启用。
