"""Launch V1 cmd_vel_adapter.

订阅 `/cmd_vel_nav2_result`（fake_yaw_base 语义）与 `/cmd_spin`，查询
`fake_yaw_base -> big_yaw_link` TF，把线速度旋到 big_yaw_link 后发布 `/cmd_vel`。
"""
# pyright: reportMissingImports=false, reportAttributeAccessIssue=false

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    args = [
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        DeclareLaunchArgument("source_frame", default_value="fake_yaw_base"),
        DeclareLaunchArgument("target_frame", default_value="big_yaw_link"),
        DeclareLaunchArgument("cmd_vel_timeout_s", default_value="0.5"),
        DeclareLaunchArgument("spin_timeout_s", default_value="0.2"),
        DeclareLaunchArgument("tf_timeout_s", default_value="0.5"),
        DeclareLaunchArgument("publish_rate_hz", default_value="50.0"),
        DeclareLaunchArgument(
            "output_cmd_vel_topic",
            default_value="/cmd_vel",
            description="适配后 big_yaw_link 速度输出；默认保持正式 /cmd_vel 接口。",
        ),
    ]

    node = Node(
        package="sentry_frame_adapter",
        executable="cmd_vel_adapter_node",
        name="cmd_vel_adapter",
        output="screen",
        parameters=[
            {
                "use_sim_time": LaunchConfiguration("use_sim_time"),
                "source_frame": LaunchConfiguration("source_frame"),
                "target_frame": LaunchConfiguration("target_frame"),
                "cmd_vel_timeout_s": LaunchConfiguration("cmd_vel_timeout_s"),
                "spin_timeout_s": LaunchConfiguration("spin_timeout_s"),
                "tf_timeout_s": LaunchConfiguration("tf_timeout_s"),
                "publish_rate_hz": LaunchConfiguration("publish_rate_hz"),
            }
        ],
        remappings=[("cmd_vel", LaunchConfiguration("output_cmd_vel_topic"))],
    )

    return LaunchDescription([*args, node])
