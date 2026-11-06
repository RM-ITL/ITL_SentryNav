# sentry_description

名义安装常量维护于仓库根 `config/robot/geometry.yaml`，URDF 模板在
`config/robot/description/sentry.urdf.xacro.in`，仿真模板在 `config/robot/simulation/`。
仓库 `scripts/compose_geometry.py` 生成 `urdf/sentry.urdf.xacro`、
`urdf/geometry.generated.xacro` 和仿真的两份普通 SDF；构建检查来源/产物一致。
这些包内文件均为产物，不能独立调参。完整入口见根 `config/README.md`。
主 xacro 继续提供 legacy/inverted_520 入口和原 TF 结构，设备 IMU 与落地 frame 的派生坐标
使用原五位小数约定。名义值与生成一致不代表完成机械标定。

机器人描述与 `robot_state_publisher` 启动包。

## 作用

- 输入：机器人几何与 xacro 参数。
- 输出：`robot_description`、静态几何 TF、`robot_state_publisher` 启动入口。
- 不负责：感知、定位、导航、串口或动态 TF 生成。

## 关键 frame

- `fake_yaw_base`：导航主 base 的上游接口帧。
- `big_yaw_link`：速度语义帧。
- `small_yaw_link`、`mid360_frame`：静态挂载帧。
- `chassis_link`：推荐的机械底盘帧。
- `base_link`：兼容帧，父节点是 `chassis_link`。

`sentry_description` 只提供模型结构；`fake_yaw_base -> big_yaw_link` 的 runtime TF owner 在实车/仿真主链中是 `sentry_localization/pose_adapter`（与 `odom -> fake_yaw_base` 同源发布），不是本包，也不是 `robot_state_publisher`。`sentry_frame_adapter/frame_publisher_node` 只用于 `sensor_only`/`sim_nav` 两个历史入口的固定 yaw 接线，不得与主链同时运行。

## 启动

```bash
ros2 launch sentry_description robot_state_publisher.launch.py
```

`robot_state_publisher` 会发布 `base_link`，因为它是 `chassis_link` 的固定子帧。需要它的通常是 RViz、旧版第三方插件或硬编码 `base_link` 的包。

`robot_state_publisher.launch.py` 的 `lidar_mount` 默认为老哨兵 `legacy`。新哨兵必须显式选
`inverted_520`：点云原点高度按 SW 522.1 mm 与带载尺量约 519 mm 取工作标称 520 mm，并与
`sentry_simulation/models/sentry_inverted` 配对。方向、水平偏置及随动关系仍待现场确认，
因此这不是完整机械外参标定，也不能据此宣称实车定位或导航已经验证。
