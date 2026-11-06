# 10-23 配置应用升级前的冻结夹具

以下目录由**实施前的真实 dirty 源码归档**生成，不是用新编译器改写 scope 冒充历史：

| 目录 | scope | semantic_sha256 |
|---|---|---|
| `entry_v3_mapping` | `entry@3` | `67ff9c34040779b8e84068a419e2cc101a0f271485fa93b043b0130fa2d82450` |
| `entry_v3_standalone` | `entry@3` | `9922f3461043cb31bbc46f738806e349ca8055f601af5c6d12f9b05aa5eeece1` |
| `execution_v1_bench` | `execution@1` | `8d854ab04c90ff2365f0b0b61146d2ac31a964d25bf57abe8336ec7e3652ca36` |

2026-10-23 的实施前归档为本地证据目录
`E/tmp/config_application_20261023_124347/source_before.tar.gz`，对应
`baseline.json` 中 780 个现存文件与 29 个已删除路径。生成前已逐文件核对 SHA-256。
归档展开到 G 的隔离 `outputs/`，仅把该旧树的 `sentry_config` 和 `sentry_bringup`
放在编译进程的 PYTHONPATH 前部；不改当前源文件、不使用 HEAD 代替未提交候选。

调用旧 API：

- `compile_entry({'entry': 'first_trial/mapping', 'world': 'trial_frozen_v3', 'robot_radius': .42}, workspace=baseline)`
- `compile_entry({'entry': 'standalone_frame'}, workspace=baseline)`
- `compile_execution(config_root=baseline / 'config', bench=True)`
- 各自通过旧 `materialize` 生成独立 no-clobber bundle。

三个夹具都是 `mode=source_preview`，不能运行。读取时使用
`load_bundle(..., allow_relocated=True)`，仅用于 inspect / values_only 比较。
它们不证明安装态一致、ROS 就绪、实际限幅、实车性能或部署成功。

`entry_v3_mapping` 钉住旧扫描门等覆盖；`entry_v3_standalone` 和
`execution_v1_bench` 专门用于 schema、执行绑定和结构默认表的隔离测试。
修改当前 schema/BINDINGS/layout 后，旧夹具的解释、比较和字节不得改变。
既有 `entry_v1_mapping` / `entry_v2_mapping` 保留原件，不重新生成。
