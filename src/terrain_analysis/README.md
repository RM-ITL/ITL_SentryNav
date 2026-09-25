# terrain_analysis 本仓维护说明

本包为有来源基线的本仓 fork，原始来源见 `UPSTREAM_BASELINE.json`。legacy、shadow、filtered 模式及严格有效期契约的默认值由宿主配置决定；生产仍保持 legacy/off。

filtered 的地面和障碍共用当前完整配对细云，按独立空间采样建立地面支持，不能借旧粗云补细云缺失区域。输出有效期取真实测量、支持票据及地面证据的最早截止；截止等号即过期。

`clearDyObs` 是针对历史缓存的清理规则。filtered 只有当前完整细测量，不执行这条依赖粗云确认的历史清理规则，避免粗云缺少对应质心时清掉当前地面/真实障碍。legacy/shadow 的历史路径保持。

C1/C2/C3 分别为实际代表点、空间支持、时间支持。空间弱候选立即保留为临时障碍；时间票必须同时满足窗口和自身有效期。已过期地面票先移除，再判断当前返回，不得让它把当前仍有效的障碍也判为过期。持续新返回可能持续占用，不能只凭启用支持算法宣称降噪。

实验参数 `mask_unknown_ground` 默认 false，只允许 strict filtered 组合。开启后，有支持的区域输出点云，无法解释的观测格以 `TerrainCloudStatus.unknown_bounds` 的平面矩形原子附带；状态保持 `ground_valid=false` 并标记 `partial_output=true`。无有效地面/输出、生产者失效、支持资源失败或截止到期均不能由该选项绕过。矩形需要由消费端完整阻塞，不能转为 free，也不能只删对应点后报告健康。

该实验可由同版 ext 合并，并由显式开启 `allow_partial_terrain` 的 IntensityVoxelLayer 在 odom 中消费。导航门和严格建图仍拒绝部分覆盖。当前只接隔离回放工具，未进入生产 launch 默认配置。

`test/obstacle_support_probe.cpp` 为不安装的离线探针，直接运行同一 C++ 支持算法；`scripts/audit_obstacle_support.py` 使用真实节点诊断点运行多窗口 C1/C2/C3 对照，单独报告整个源帧是否可用，不能用子集点数替代 costmap 效果。
