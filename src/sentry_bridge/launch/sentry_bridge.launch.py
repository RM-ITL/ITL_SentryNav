"""Launch sentry_bridge with mock or real serial.

真串口协议实现见本包 `PROTOCOL.md`，当前 wire v3 确认稿。

- 默认 `mock_serial:=true`：不开串口，发零值上行话题，保证无硬件环境下链路可启动
- 真串口：`use_serial:=true mock_serial:=false device_name:=/dev/gimbal`
- pty 回环自测：把 `device_name` 指向 socat 建的 pty，见
  `src/sentry_bridge/test/serial_loopback_test.py`
"""
# pyright: reportMissingImports=false, reportAttributeAccessIssue=false

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch_ros.actions import Node
from sentry_config import resolve
from sentry_config.launch import execution_launch_parameters



def generate_launch_description() -> LaunchDescription:
    tuning = resolve("competition")
    defaults = {name: str(value) for name, value in tuning.node_parameters("bridge").items()}
    args = [
        DeclareLaunchArgument("use_serial", default_value="false"),
        DeclareLaunchArgument("mock_serial", default_value="true"),
        # 只用 udev 软链：C 板复位会重新枚举，ttyACM0 可能变 ttyACM1（协议 §1）
        DeclareLaunchArgument("device_name", default_value="/dev/gimbal"),
        # CDC 上波特率是摆设（协议 §1），保留仅为 pty 与 USB-TTL 回退路径
        DeclareLaunchArgument("baudrate", default_value=defaults["baudrate"]),
        DeclareLaunchArgument("status_rate_hz", default_value=defaults["status_rate_hz"]),
        DeclareLaunchArgument("gimbal_rate_hz", default_value=defaults["gimbal_rate_hz"]),
        # 下行频率，与协议 §5.1 一致
        DeclareLaunchArgument("chassis_tx_rate_hz", default_value=defaults["chassis_tx_rate_hz"]),
        DeclareLaunchArgument("gimbal_tx_rate_hz", default_value=defaults["gimbal_tx_rate_hz"]),
        DeclareLaunchArgument("decision_tx_rate_hz", default_value=defaults["decision_tx_rate_hz"]),
        DeclareLaunchArgument("cmd_vel_timeout_s", default_value=defaults["cmd_vel_timeout_s"]),
        DeclareLaunchArgument("gimbal_cmd_timeout_s", default_value=defaults["gimbal_cmd_timeout_s"]),
        DeclareLaunchArgument("decision_timeout_s", default_value=defaults["decision_timeout_s"]),
        DeclareLaunchArgument("uplink_timeout_s", default_value=defaults["uplink_timeout_s"]),
        DeclareLaunchArgument(
            "shoot_state_timeout_s", default_value=defaults["shoot_state_timeout_s"],
            description="B2 弹速/发射状态缓存的新鲜度预算；过期只影响自瞄诊断，不影响导航链",
        ),
        # fail-closed 传统：无决策发布者时许可位取 false（协议 §7.1.1）。
        # 注意帧仍会无条件以 20 Hz 发送——停发会被电控当成 bridge 挂了。
        DeclareLaunchArgument("decision_default_permit", default_value="false"),
        # 底盘反馈的云台系反变换。⚠ 只进诊断话题 chassis/feedback_gimbal_frame，
        # 严禁被实时控制链订阅（协议 §6.6.1 ③）
        DeclareLaunchArgument("publish_gimbal_frame_feedback", default_value="true"),
    ]

    node = Node(
        package="sentry_bridge",
        executable="sentry_bridge_node",
        name="sentry_bridge",
        output="screen",
        parameters=[execution_launch_parameters("bridge", tuning)],
    )

    return LaunchDescription([*args, node])
