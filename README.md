# ITL_SentryNav

ROS 2 Humble 哨兵导航工作区：MID360 → Point-LIO → terrain → Nav2 → 速度坐标适配/安全门 → 串口桥。

- `src/`：ROS 包，职责与来源见 [MANIFEST.md](MANIFEST.md)。
- `nav.sh` / `scripts/nav/`：运维入口与远端/地图/部署/RViz 模块；CLI 解析在 `scripts/nav_options.sh`。
- `config/`：本项目唯一人工维护运行配置源，按 sensors/localization/perception/planning/control/communication 分组；robot 保存机械/模型，profiles 只存场景差异，machines 保留运维连接。先读 [config/README.md](config/README.md)。
- `src/sentry_config/` / `nav.sh params`：严格解析、来源解释、固定入口计划与运行证据核对。tuning@5 显式引用功能源、场景、资源与启动预算，兼容 @2/@3/@4。日常改 YAML 后，下一次 first-trial 或计划式仿真自动冻结采用；首次代码升级仍需构建。类型/表示/算法关系、身份与故障处理继续检查。
- `scripts/compose_geometry.py` / `compose_localization.py` / Nav2 合成器：从根配置生成既有包路径下的完整 YAML、xacro/SDF；产物不是第二套维护源。
- `scripts/config_contracts.py`：共享 terrain、参数类型/范围及安装一致性检查。
- `scripts/analyze_navigation.py`：只读录包的控制区间、路径/代价图/速度分析与图表；保留证据缺口。
- `SOURCE_LOCK.json`：外部源码内容锁；部署另生成逐文件 `deployment_manifest.json`。

源码契约：

- [启动参数](src/sentry_bringup/LAUNCH_ARGS.md)
- [导航模块](src/sisyphus_nav/README.md)
- [Nav2 参数维护](src/sisyphus_nav/config_sources/README.md)
- [串口协议](src/sentry_bridge/PROTOCOL.md)

本地操作、当前实车状态和交接在项目 `docs/`，按约定由 Git exclude 忽略，不随源码交付。
从共享工作区接手时先找唯一的本地 docs 入口；不要把旧录包/缓存/其它分支当当前默认配置。

`build/`、`install/`、`log/` 是产物；`outputs/`、`tmp/` 是本地证据与工作文件，不是部署源码。
