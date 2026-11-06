# pyright: reportMissingImports=false, reportAttributeAccessIssue=false

"""启动真实仿真运动链并接入 cmd_vel_adapter，用于非零云台端到端判据。"""

from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from sentry_config.layout import simulation_runtime
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description() -> LaunchDescription:
    settings = simulation_runtime(Path(get_package_share_directory('sentry_simulation')) / 'config/runtime.yaml')
    motion_chain = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution(
                [FindPackageShare("sentry_simulation"), "launch", "motion_probe_bringup.launch.py"]
            )
        ),
        launch_arguments={
            "world": LaunchConfiguration("world"),
            "headless": LaunchConfiguration("headless"),
            "drive_profile": LaunchConfiguration("drive_profile"),
            "lidar_mount": LaunchConfiguration("lidar_mount"),
            "sim_point_time_span_s": LaunchConfiguration("sim_point_time_span_s"),
        }.items(),
    )

    cmd_vel_adapter = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution(
                [FindPackageShare("sentry_frame_adapter"), "launch", "cmd_vel_adapter.launch.py"]
            )
        ),
        launch_arguments={
            "use_sim_time": "true",
            "output_cmd_vel_topic": "/cmd_vel_sim",
        }.items(),
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument("world", default_value="height_gate_test"),
            DeclareLaunchArgument("headless", default_value="true"),
            DeclareLaunchArgument("drive_profile", default_value="force"),
            DeclareLaunchArgument(
                "lidar_mount",
                default_value="legacy",
                choices=["legacy", "inverted_520"],
                description="雷达安装 preset（legacy/inverted_520），透传给 motion_probe 链。",
            ),
            DeclareLaunchArgument("sim_point_time_span_s", default_value=settings['point_time_span_s']),
            motion_chain,
            # motion probe 内定位 t=8 s、executor t=12 s；adapter 再晚两秒，避免启动瞬态。
            TimerAction(period=14.0, actions=[cmd_vel_adapter]),
        ]
    )
