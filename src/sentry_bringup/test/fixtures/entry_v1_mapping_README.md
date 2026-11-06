# entry_v1_mapping 冻结 fixture（scope entry@1）

2026-10-16 由 P4 实施前的安装编译器产出，命令：

    python3 -m sentry_bringup.plan_cli plan --installed --entry first_trial/mapping \
        --world trial_test --robot-radius 0.22 --output <dir>

性质：entry first_trial/mapping@1、scope entry@1、policy readiness@1、mode installed。
用途：P4/R6 版本分派回归——新代码必须仍能按 @1 语义校验/解释/比较该 bundle，
且不得把 P4 新增键（pose_adapter 的 lio_timeout_s）补进旧计划。
读取方式：load_bundle(dir, allow_relocated=True)；仅 inspect/values_only，
不是运行证据，也不是任何实车/仿真验收。
