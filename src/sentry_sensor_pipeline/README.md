# sentry_sensor_pipeline

`sentry_sensor_pipeline` 是 Mid360 驱动输出与本项目稳定消息契约之间的边界层，不负责定位、TF 估计、规划或控制。

运行默认统一维护于根 `config/sensors/pipeline.yaml`、`livox_driver.yaml`、`mid360_livox.json`；
录包 QoS 在 `config/sensors/recording/`，建图扫描门在 `config/localization/mapping/scan_gate.yaml`。
安装仍提供兼容的 package-share 路径；不要把包内副本或节点直接启动后备值当第二套维护源。
入口显式选择真实/仿真时钟与输入模式，值/类型与只读契约不变，详见根 `config/README.md`。

## 运行时数据契约

| 输入 | 类型/实际语义 | 输出 | 处理 |
| --- | --- | --- | --- |
| `/livox/lidar` | `livox_ros_driver2/msg/CustomMsg`，`mid360_frame` | `/sensor/mid360/lidar` | 检查点数、timebase、逐点时间与有限坐标后原样转发，供真实 Point-LIO 使用。 |
| `/livox/lidar/pointcloud` | `sensor_msgs/msg/PointCloud2`，`mid360_frame` | `/sensor/mid360/cloud` | 检查字段、步长、长度、有限坐标和时间后原样转发。 |
| `/livox/imu` | `sensor_msgs/msg/Imu`，驱动标签为 `livox_frame` | `/sensor/mid360/imu` | 检查六轴有限性与时间；仅将标签规范化为 `mid360_imu_frame`，保留其余字段。 |
| 三路有效消息 | cloud 10 Hz、IMU 200 Hz 期望值 | `/sensor/mid360/health` | 仅有效消息进入频率窗口；任一路无效、过期或低频都会降级。 |
| `/mapping/scan_raw` | 已由 terrain 投影的 LaserScan | `/mapping/scan` | `mapping_scan_gate` 丢弃不足 3 条有效测距的扫描，保留其余消息的测量戳与 frame。仅建图分支使用。 |

正式 Point-LIO 订阅 `/sensor/mid360/lidar` 和 `/sensor/mid360/imu`，非法数据不会进入估计器。
`xfer_format=4` 时驱动同时提供两种原始点云。原始流保留用于录包和诊断。

所有输入要求非零且合法的 header；跨帧 header 和帧末测量时刻均严格推进。默认帧末年龄不超过
0.5 s、超前不超过 0.05 s、点云跨度在 (0, 0.2] s 内。**帧内数组允许时间无序**：真实 Livox
组帧已有该现象，使用最小/最大逐点时间判断，不排序、不重写消息。无效输入不更新有效时间基线，
并清空相应频率窗口；恢复后重新累计有效样本。最低频率为点云 5 Hz、IMU 100 Hz。
频率、窗口、时间预算必须是有限正数，最低频率不得超过预期频率，否则启动失败。

仿真显式使用 `require_custom_msg=false`，Point-LIO 改从 `/sensor/mid360/cloud` 读取
校验后的 PointCloud2；`use_sim_time=true` 本身不会关闭 CustomMsg 保护，真实 bag 回放仍走主链。

建图过滤器避免把全 `inf` 等无有效测距的扫描送入 SLAM。建图配置另外允许按最高 5 Hz
接收静止扫描；过滤器不修改测距或位姿，也不产生额外 TF。

## Frame 边界

- `mid360_frame` 是官方点云 O-XYZ 测量坐标系。
- `mid360_imu_frame` 是内置 IMU 原点；三轴与点云坐标系同向，但原点不同。
- IMU 转发只修正错误/不可查询的消息标签，不执行数值坐标变换。
- PointCloud2 转发不声称已变换到 `big_yaw_link`。

严格坐标定义和证据等级见 `docs/reference/COORDINATE_TF_CONTRACT.md`。`normalizeMid360Sample()` 及其 mock 类型是早期契约测试辅助代码，不代表当前硬件运行路径。

## 首次上电静止 bag 门禁

包内另提供两项只读取证工具，不改变运行链：

- 安装 `config/real_sensor_bag_qos.yaml`（维护源为根 `config/sensors/recording/real_sensor_bag_qos.yaml`）：录制端对四路传感器流统一请求 Best Effort，以同时兼容
  Livox 驱动的默认 Reliable 发布者和 pipeline 的 SensorDataQoS/Best Effort 输出；health
  请求 Reliable，`/tf_static` 请求 Transient Local，避免录制发现顺序或默认 QoS 造成空证据。
- 已安装命令 `verify_real_sensor_bag`：离线检查必要话题/类型、频率、header 时间、frame、
  pipeline 的 IMU 透明转发、静止 IMU、health、`inverted_520` 静态 TF 以及原始点云地面平面。
  任何缺失或解析异常均以非零退出码 fail-closed。

点云 header 是当前 Livox 驱动的首点时刻。检查器保留首点戳严格递增检查，并从 CustomMsg
的 offset_time、PointCloud2 的逐点绝对 timestamp 求帧末时间；延迟预算按帧末到录制时刻
计算，中位数仍为 0.10 s、P99 仍为 0.50 s。逐点时间缺失/非有限、首点不匹配、帧末不递增，
或帧跨度不在 (0, 0.2] s 内都失败。0.2 s 是当前 10 Hz profile 的异常跨度上界；不能靠
伪造超长帧抵消陈旧延迟。运行节点也采用同一测量范围语义，不改传感器时间戳或 IMU。

它只证明某段静止数据与当前 `inverted_520` 候选自洽，**不能**证明水平偏移、yaw 方向或
雷达随哪一级机构转动。完整录制命令、自动阈值与人工轴向/随动门禁只维护在
`docs/guide/02-真车建图.md` 第 3 节；本 README 不复制操作命令。

## 时钟参数

`mid360_pipeline.launch.py` 显式透传 `use_sim_time`，默认 false。仿真选择 true 后，
健康时间戳和频率窗口使用同一 ROS 时钟；实车保持系统时间。点云和 IMU 的原始测量戳与数据不因这个参数改变。
