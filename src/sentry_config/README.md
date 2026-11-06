# sentry_config

独立配置解析/冻结库，不拥有业务节点、设备、TF 或安全放行。唯一人工维护入口是仓库根
[config/README.md](../../config/README.md)。工厂 tuning@5 显式引用功能文件、profiles、resources 和 application；
43 个逻辑键、组件运行默认、原生参数和模型/通信资源分别在根 config 的功能目录维护。
整个 config 树安装到本包 share，原生消费包另安装兼容副本/生成物；不回找源码或旧包内配置。

## 模块职责

- `core.py`：严格 YAML、类型/唯一键/继承、固定顺序、同字节行号/注释/SHA；兼容 tuning@2/@3/@4/@5。
- `data.py`：工厂/显式数据的稳定读取和冻结；@4 每个引用文件有独立身份，缺失不 fallback。
- `application.py`：正常启动的安装态准备；冻结所选数据图与启动/预检预算，只写本次 bundle。
- `layout.py`：显式资源槽、功能源路径、组件与附属运行配置的结构/类型校验；不存数值默认。
- `schema.py`：43 键的类型、单位、范围、绑定和生效契约，**不存默认值**。
- `execution.py` / `components.py`：纯绑定与结构不变量；组件默认读取功能 YAML，DEFAULTS 仅为兼容视图。
- `nav2gen.py`：冻结 Nav2 功能源，合成原六个逻辑片段/四个完整 profile，保留逐叶真实来源。
- `localizationgen.py`：Point-LIO 公共源加六项仿真差异，生成原完整仿真接口；不新增算法默认。
- `navigation.py`：首轮覆盖、包络/膨胀派生；几何/terrain/LIO 的人工值不复制到 Python。
- `cli.py` / 根 `scripts/params.py`：只读查询/检查；`generate` 统一生成全部已登记配置产物。
- `migration.py`：只显式离线转换旧七文件目录，不参与运行选源，不覆盖原数据。
- `inspection.py`：只解释冻结值与实际维护路径，不读今天的文件补造旧来源。
- `plan.py` / `resources.py` / `compare.py` / `evidence.py`：固定计划、完成标志、资源绑定、历史证据和分层比较。
- `ros_yaml.py`：经 Humble 对照的受控子集；不支持的数组/重叠选择器等明确拒绝。
- `query_lease.py`：同机同域查询协调，不是 DDS 权限隔离。

## 数据、版本与边界

正常 first-trial 与两类计划式仿真默认明确选择工作区根配置；也可显式替换数据。
@5 引用完整功能图，不与旧 native 槽混用；@3/@4 保留显式 native 槽、未声明项用安装工厂源的引用边界。
文件至多 1 MiB，@4 逻辑引用总量至多 16 MiB；文件/同字节来源冻结后不重读原显式数据。
日常改所选 YAML 后下一次正常启动自动准备，无需手工 generate/build/plan；首次代码升级仍须构建。
发布工厂副本时仍生成/重建并核安装一致性；所有数据更新均需新 bundle/冷启动，不认证任意热更新。

新 execution 切片为 execution@2，完整入口仍为 RunPlan schema 2 / entry@4 / readiness@2。
旧 entry@1/@2/@3、execution@1 按冻结契约解释，不追补今日键或改变旧 bundle 字节。
旧格式新编译使用当前数值规则；已知原生值按真实类型/表示/关联校验，未知结构拒绝。
限幅与健康预算来自本次 YAML，不另设固定试车审批值；TF/串口 owner、接线和故障处理仍独立保持。

plan/explain 默认 JSON，显式 `--format text` 才输出人类摘要。来源、派生、inactive、版本默认与
运行观察分开；source preview 不可执行。程序/插件身份、入口许可与真实 receipt 由完整计划另核。
语义 hash 覆盖 typed 启动值、接线、阶段和资源，bundle hash 另含路径、来源及实现身份；不是授权签名。

bundle 目标存在即拒绝覆盖；ext4 使用 no-clobber rename，NTFS 最后提交 COMPLETE。
搬迁或实现漂移后的旧 bundle 可离线解释/values_only 比较，不自动获得执行资格。
run_attested 还需独立预期 receipt、阶段/角色覆盖、进程/节点和时间身份；参数相等不等于 live/READY。

完整操作与验证边界在唯一 E/docs 的 guide/13、guide/23；测试辅助代码位于 test，不属于运行默认。
