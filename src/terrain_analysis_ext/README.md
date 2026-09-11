# terrain_analysis_ext 本仓维护说明

2026-09-08 从 ITL_SentryUpstream 当前目录复制为本仓真源码，上游 HEAD 为 e327af97；实际来源文件哈希另存。原版权和许可证保留。

近场 terrain_map 现在保留来源时间和接收时间，并校验 odom frame。localTerrainMapTimeout 默认 0.3 s；测量时间差和节点 ROS 时钟下的接收年龄都必须在有效期内。缺失、过期、未来戳、错误 frame 时暂停整帧 terrain_map_ext，不能只删除近场后继续用远处射线更新地图。

节点 ROS 时钟用于接收年龄，兼容 use_sim_time 和低实时率回放。新鲜近场恢复后自动恢复发布，输出继续使用当前 registered scan 的测量时间。

建图采用 sentry_localization/config/mapping_terrain.yaml，按接近 0.60 m 的整车高度加 0.05 m 余量，近远场统一保留相对估计地面高度 <0.65 m。导航自己的 terrain 参数独立维护。

运行回归位于 sentry_bringup/test/mapping_pipeline_runtime_test.py，覆盖近远场高度、断流、未来戳、错误 frame、冻结戳和恢复。
