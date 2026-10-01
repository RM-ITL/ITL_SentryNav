# ITL_SentryNav

ROS 2 Humble 哨兵导航工作区：MID360 → Point-LIO → terrain → Nav2 → 速度坐标适配/安全门 → 串口桥。

- `src/`：ROS 包，职责与来源见 [MANIFEST.md](MANIFEST.md)。
- `nav.sh` / `scripts/nav/`：运维入口与远端/地图/部署/RViz 模块；CLI 解析在 `scripts/nav_options.sh`。
- `config/machines/`：机器连接与构建依赖位置。
- `src/sisyphus_nav/config_sources/`：Nav2 公共参数与场景差异；运行时仍加载 `config/nav2_params*.yaml`。
- `src/sentry_description/config/geometry.yaml`：两种现有安装 preset 的名义几何，共同生成 xacro 属性与普通 SDF。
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
