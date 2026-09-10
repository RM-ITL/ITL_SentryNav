"""Compatibility entry for the strict Odin1 relocalization sidecar."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription(
        [
            DeclareLaunchArgument("config_file", default_value=""),
            DeclareLaunchArgument("map_file", default_value=""),
            DeclareLaunchArgument("map_dir", default_value=""),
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
                    "driver_mode": "relocalization",
                    "config_file": LaunchConfiguration("config_file"),
                    "map_file": LaunchConfiguration("map_file"),
                    "map_dir": LaunchConfiguration("map_dir"),
                    "launch_rviz": LaunchConfiguration("launch_rviz"),
                    "require_relocalization_tf": "true",
                }.items(),
            ),
        ]
    )
