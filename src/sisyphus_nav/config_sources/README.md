# Nav2 旧维护路径说明

这里不再存放人工维护参数。唯一维护源是仓库根 [config/](../../../config/README.md)，
片段清单为 `config/resources.yaml#nav2_fragments`：

- common：`localization/amcl.yaml`、`planning/navigation.yaml`、`control/controller.yaml`、
  `perception/costmap.yaml`、`planning/planner.yaml`、`control/recovery.yaml`。
- terrain：`perception/terrain.yaml`，同时派生建图 terrain。
- 场景差异：`profiles/nav2/`。

| 输出 profile | 保持的合并顺序 |
|---|---|
| terrain_static | common → terrain → terrain_static |
| terrain | common → terrain → terrain_rolling |
| simulation | common → terrain → simulation |
| scan_legacy | common → scan_legacy |

映射递归合并，列表整体替换；重复键、重叠公共维护 owner、缺失输入/生成漂移拒绝。
本包 `scripts/compose_nav2_params.py --check/--write/--profile/--provenance` 接口保持，
根 `nav.sh params generate` 统一生成所有配置产物。运行时仍读普通 `config/nav2_params*.yaml`。
首轮覆盖由根 `config/profiles/first_trial.yaml` 派生，不直接修改生成覆盖。

安装的 factory_sources 是冻结快照与原生完整片段兼容接口，不是日常编辑目录。
显式 native common 输入仍须完整，不能用六个功能文件之一冒充整个 common。
原生类型/表示/关联、入口时钟/半径/首轮派生、inactive 与实际运行核对边界见根 config README。
正常计划式入口按所选 YAML 自动生成本次 bundle；工厂生成/重建流程用于软件发布与一致性检查。
