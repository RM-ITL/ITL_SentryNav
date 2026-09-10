# loam_interface 本仓维护说明

2026-09-08 从 ITL_SentryUpstream 当前目录复制为本仓真源码，上游 HEAD 为 e327af97；实际来源文件哈希保存在本轮 mapping_fixes/fork_provenance.json。原版权和许可证保留。

本仓修改：点云和里程计共用 ensureTransform，就绪前不发布派生数据；查不到静态变换时立即返回并限频告警，不阻塞等待另一条回调。初始化为单位矩阵只保证内存合法，不代表外参就绪。

这两个配置 frame 应提供静态落地变换。消息时间戳保持原值，节点不成为新的 TF owner。运行回归位于 sentry_bringup/test/mapping_pipeline_runtime_test.py。
