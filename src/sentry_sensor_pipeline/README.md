# sentry_sensor_pipeline

`sentry_sensor_pipeline` 是 Mid360 驱动输出与本项目稳定消息契约之间的边界层，不负责定位、TF 估计、规划或控制。

## 运行时数据契约

| 输入 | 类型/实际语义 | 输出 | 处理 |
| --- | --- | --- | --- |
| `/livox/lidar/pointcloud` | `sensor_msgs/msg/PointCloud2`，`mid360_frame` | `/sensor/mid360/cloud` | 原样转发，保留测量时间戳和 frame。 |
| `/livox/imu` | `sensor_msgs/msg/Imu`，数值属于 Mid360 内置 IMU，驱动标签为 `livox_frame` | `/sensor/mid360/imu` | 仅把标签规范化为 `mid360_imu_frame`，不旋转、不平移、不改时间戳或测量值。 |
| 两路到达频率 | cloud 10 Hz、IMU 200 Hz 期望值 | `/sensor/mid360/health` | 滑动窗口检测缺流/低频并发布 `SensorHealth`。 |

Point-LIO 的点云仍直接订阅 `/livox/lidar` 的 `livox_ros_driver2/CustomMsg`，以保留逐点时间；IMU 则订阅规范化后的 `/sensor/mid360/imu`。`xfer_format=4` 时驱动同时提供这两种点云输出。

## Frame 边界

- `mid360_frame` 是官方点云 O-XYZ 测量坐标系。
- `mid360_imu_frame` 是内置 IMU 原点；三轴与点云坐标系同向，但原点不同。
- IMU 转发只修正错误/不可查询的消息标签，不执行数值坐标变换。
- PointCloud2 转发不声称已变换到 `big_yaw_link`。

严格坐标定义和证据等级见 `docs/reference/COORDINATE_TF_CONTRACT.md`。`normalizeMid360Sample()` 及其 mock 类型是早期契约测试辅助代码，不代表当前硬件运行路径。
