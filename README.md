# ITL_SentryNav

哨兵导航宿主仓。

定位与 `ITL_SentryUpstream` 同级，作为下一代哨兵导航的真源仓库。本仓只承载导航（含定位、感知、决策、桥接）相关代码与配置，不涉及自瞄。

## 当前状态

**v0.1 计划阶段**。源码与配置将按 `docs/ROADMAP.md` S1 阶段开始迁入。

## 文档

- [`docs/ARCHITECTURE.md`](docs/ARCHITECTURE.md) — 平台架构 v0.1（11 维架构决策、模块边界、TF/Topic 拓扑、多源抽象、红线、风险清单）
- [`docs/ROADMAP.md`](docs/ROADMAP.md) — S1–S7 半年推进路线图（含每阶段交付物、验证标准、退路、质量门）

## 相关仓库（外部参考）

| 仓库 | 角色 | 与本仓关系 |
|---|---|---|
| `ITL_SentryUpstream` | pb2025 体系当前主链宿主仓 | 旧主链参考，本仓继承其接口/审计结论，逐步替代 |
| `ITL_AutoAim` | 自瞄主仓 | 跨仓边界，本仓仅通过 `/gimbal/state`、`/gimbal/cmd` 与之交互 |
| `itl_sentry_ws` | 比赛部署组合工作空间 | 部署时通过 symlink 把本仓 + ITL_AutoAim 组合 |
| `sentry_nav_ws` | 5/10–11 探索性工作空间 | 接口契约（`NAVIGATION_INTERFACE.md` 等）来源，将在 S1 阶段整合并归档 |
| `cod_upstream_ws/cod_navigation` | COD 战队 RM2026 RMUL 开源 | 零件参考（MPPI 调参、GoalApproachController、waypoint_editor、STVL） |
| `odin_ws` | Odin O1 ROS 驱动工作空间 | S4+ 阶段通过 `sentry_odin_overlay` opt-in 包接入 |
# ITL_SentryNav
