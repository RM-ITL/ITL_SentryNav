"""Launch V1 cmd_vel_adapter.

订阅 `/cmd_vel_nav2_result`（fake_yaw_base 语义）与 `/cmd_spin`，查询
`fake_yaw_base -> big_yaw_link` TF，把线速度旋到 big_yaw_link 后发布 `/cmd_vel`。
"""
# pyright: reportMissingImports=false, reportAttributeAccessIssue=false

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from sentry_config import resolve
from sentry_config.launch import execution_launch_parameters


def generate_launch_description() -> LaunchDescription:
    tuning = resolve("standalone_frame")
    args = [
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        DeclareLaunchArgument("source_frame", default_value="fake_yaw_base"),
        DeclareLaunchArgument("target_frame", default_value="big_yaw_link"),
        DeclareLaunchArgument("cmd_vel_timeout_s", default_value=tuning.text("execution.command_timeout_s")),
        DeclareLaunchArgument("spin_timeout_s", default_value=tuning.text("execution.adapter.spin_timeout_s")),
        DeclareLaunchArgument("tf_timeout_s", default_value=tuning.text("execution.adapter.tf_timeout_s")),
        DeclareLaunchArgument("publish_rate_hz", default_value=tuning.text("execution.adapter.publish_rate_hz")),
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
        parameters=[execution_launch_parameters("adapter", tuning)],
        remappings=[("cmd_vel", LaunchConfiguration("output_cmd_vel_topic"))],
    )

    return LaunchDescription([*args, node])
