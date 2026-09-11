"""Run the existing Mid360 competition chain with an optional Odin1 sidecar.

The parent launch owns the normal Mid360/Point-LIO path. Odin is started by the
opt-in overlay as a separate child and never owns a main-tree TF edge here.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description() -> LaunchDescription:
    competition = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution(
                [FindPackageShare("sentry_bringup"), "launch", "competition.launch.py"]
            )
        ),
        launch_arguments={
            "world": LaunchConfiguration("world"),
            "mode": LaunchConfiguration("mode"),
            "use_static_map": LaunchConfiguration("use_static_map"),
            "use_serial": LaunchConfiguration("use_serial"),
            "mock_serial": LaunchConfiguration("mock_serial"),
            "device_name": LaunchConfiguration("device_name"),
            "use_rviz": LaunchConfiguration("use_rviz"),
            "start_bridge": LaunchConfiguration("start_bridge"),
            "gate_require_bridge": LaunchConfiguration("gate_require_bridge"),
            "localization_mode": LaunchConfiguration("localization_mode"),
            "start_terrain_obstacles": LaunchConfiguration("start_terrain_obstacles"),
            "nav2_params_file": LaunchConfiguration("nav2_params_file"),
            "legacy_nav_validation": LaunchConfiguration("legacy_nav_validation"),
            "lidar_mount": LaunchConfiguration("lidar_mount"),
        }.items(),
    )

    odin = IncludeLaunchDescription(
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
            "driver_mode": LaunchConfiguration("odin_driver_mode"),
            "config_file": LaunchConfiguration("odin_config_file"),
            "map_file": LaunchConfiguration("odin_map_file"),
            "map_dir": LaunchConfiguration("odin_map_dir"),
            "launch_rviz": LaunchConfiguration("odin_launch_rviz"),
            "start_driver": LaunchConfiguration("start_odin_driver"),
            # The dual entry is explicitly degradable: an absent or dead Odin
            # sidecar must not tear down the working Mid360 parent launch.
            "require_driver": "false",
            "start_adapter": LaunchConfiguration("start_odin_adapter"),
            "start_tf_monitor": LaunchConfiguration("start_odin_tf_monitor"),
            "require_relocalization_tf": LaunchConfiguration(
                "require_odin_relocalization_tf"
            ),
            "adapter_config_file": LaunchConfiguration("odin_adapter_config_file"),
            "tf_config_file": LaunchConfiguration("odin_tf_config_file"),
            "use_sim_time": "false",
        }.items(),
    )

    args = [
        DeclareLaunchArgument("world", default_value="full_test_20260719"),
        DeclareLaunchArgument("mode", default_value="reality"),
        DeclareLaunchArgument("use_static_map", default_value="true"),
        DeclareLaunchArgument("use_serial", default_value="false"),
        DeclareLaunchArgument("mock_serial", default_value="true"),
        DeclareLaunchArgument("device_name", default_value="/dev/gimbal"),
        DeclareLaunchArgument("use_rviz", default_value="false"),
        DeclareLaunchArgument("start_bridge", default_value="true"),
        DeclareLaunchArgument("gate_require_bridge", default_value="true"),
        DeclareLaunchArgument("localization_mode", default_value="lio_only"),
        DeclareLaunchArgument("start_terrain_obstacles", default_value="true"),
        DeclareLaunchArgument("nav2_params_file", default_value=""),
        DeclareLaunchArgument("legacy_nav_validation", default_value="false"),
        DeclareLaunchArgument("lidar_mount", default_value="legacy"),
        DeclareLaunchArgument(
            "odin_driver_mode",
            default_value="odom",
            description="Odin child mode: odom or relocalization.",
        ),
        DeclareLaunchArgument("odin_config_file", default_value=""),
        DeclareLaunchArgument("odin_map_file", default_value=""),
        DeclareLaunchArgument("odin_map_dir", default_value=""),
        DeclareLaunchArgument("odin_launch_rviz", default_value="false"),
        DeclareLaunchArgument("start_odin_driver", default_value="true"),
        DeclareLaunchArgument("start_odin_adapter", default_value="true"),
        DeclareLaunchArgument("start_odin_tf_monitor", default_value="true"),
        DeclareLaunchArgument("require_odin_relocalization_tf", default_value="false"),
        DeclareLaunchArgument("odin_adapter_config_file", default_value=""),
        DeclareLaunchArgument("odin_tf_config_file", default_value=""),
    ]
    return LaunchDescription([*args, competition, odin])
