"""Compatibility entry for the strict Odin1 odometry sidecar."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription(
        [
            DeclareLaunchArgument("config_file", default_value=""),
            DeclareLaunchArgument("launch_rviz", default_value="false"),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    PathJoinSubstitution(
                        [
                            FindPackageShare("sentry_odin_overlay"),
                            "launch",
                            "odin1_overlay.launch.py",
                        ]
                    )
                ),
                launch_arguments={
                    "driver_mode": "odom",
                    "config_file": LaunchConfiguration("config_file"),
                    "launch_rviz": LaunchConfiguration("launch_rviz"),
                }.items(),
            ),
        ]
    )
