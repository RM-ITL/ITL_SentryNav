"""Launch sentry_bridge with mock or real serial.

S2 阶段：mock_serial:=true 默认（不开串口）。真串口 I/O 在 S2.F 老哨兵实测时按需补。
"""
# pyright: reportMissingImports=false, reportAttributeAccessIssue=false

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    args = [
        DeclareLaunchArgument("use_serial", default_value="false"),
        DeclareLaunchArgument("mock_serial", default_value="true"),
        DeclareLaunchArgument("device_name", default_value="/dev/ttyACM0"),
        DeclareLaunchArgument("status_rate_hz", default_value="20.0"),
        DeclareLaunchArgument("gimbal_rate_hz", default_value="100.0"),
    ]

    node = Node(
        package="sentry_bridge",
        executable="sentry_bridge_node",
        name="sentry_bridge",
        output="screen",
        parameters=[
            {
                "use_serial": LaunchConfiguration("use_serial"),
                "mock_serial": LaunchConfiguration("mock_serial"),
                "device_name": LaunchConfiguration("device_name"),
                "status_rate_hz": LaunchConfiguration("status_rate_hz"),
                "gimbal_rate_hz": LaunchConfiguration("gimbal_rate_hz"),
            }
        ],
    )

    return LaunchDescription([*args, node])
