# pyright: reportMissingImports=false, reportAttributeAccessIssue=false

"""Main entry point for sisyphus_nav bringup.

Composes localization, navigation, robot_state_publisher, and optional RViz
into a single launch description.  This is the file users invoke on the
sentinel robot:

    ros2 launch sisyphus_nav sisyphus_bringup.launch.py map:=/path/to/map.yaml
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def _is_enabled(value: str) -> bool:
    return value.lower() not in ("false", "0", "no", "off", "")


def _resolve_rviz_config(rviz_config_raw: str) -> str:
    if rviz_config_raw:
        return rviz_config_raw
    try:
        nav2_bringup_dir = get_package_share_directory("nav2_bringup")
        return os.path.join(nav2_bringup_dir, "rviz", "nav2_default_view.rviz")
    except Exception:
        return ""


def _launch_setup(context, *args, **kwargs):
    use_sim_time_str = context.launch_configurations.get("use_sim_time", "false")
    map_str = context.launch_configurations.get("map", "")
    use_rviz_str = context.launch_configurations.get("use_rviz", "false")
    rviz_config_str = context.launch_configurations.get("rviz_config", "")
    start_localization_str = context.launch_configurations.get("start_localization", "true")
    start_odom_bridge_str = context.launch_configurations.get("start_odom_bridge", "true")
    start_robot_state_publisher_str = context.launch_configurations.get(
        "start_robot_state_publisher", "true"
    )

    sisyphus_nav_dir = get_package_share_directory("sisyphus_nav")
    params_file = os.path.join(sisyphus_nav_dir, "config", "nav2_params.yaml")

    # ── Localization ──────────────────────────────────────────────
    localization = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([
                FindPackageShare("sisyphus_nav"),
                "launch",
                "localization.launch.py",
            ])
        ),
        launch_arguments={
            "use_sim_time": use_sim_time_str,
            "map": map_str,
            "params_file": params_file,
        }.items(),
    )

    # ── Navigation ────────────────────────────────────────────────
    navigation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([
                FindPackageShare("sisyphus_nav"),
                "launch",
                "navigation.launch.py",
            ])
        ),
        launch_arguments={
            "use_sim_time": use_sim_time_str,
            "map": map_str,
            "params_file": params_file,
        }.items(),
    )

    # ── Odom bridge (point_lio → Nav2 frame translation) ──────────
    odom_bridge_node = Node(
        package="sisyphus_nav",
        executable="odom_bridge",
        name="odom_bridge",
        output="screen",
        remappings=[
            ("~/input_odom", "/aft_mapped_to_init"),
            ("~/output_odom", "/odom"),
        ],
        parameters=[{"use_sim_time": LaunchConfiguration("use_sim_time")}],
    )

    # ── Robot state publisher ─────────────────────────────────────
    robot_state_publisher = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([
                FindPackageShare("sentry_description"),
                "launch",
                "robot_state_publisher.launch.py",
            ])
        ),
        launch_arguments={
            "use_sim_time": use_sim_time_str,
        }.items(),
    )

    # ── RViz (optional) ──────────────────────────────────────────
    actions = []
    if _is_enabled(start_localization_str):
        actions.append(localization)
    actions.append(navigation)
    if _is_enabled(start_odom_bridge_str):
        actions.append(odom_bridge_node)
    if _is_enabled(start_robot_state_publisher_str):
        actions.append(robot_state_publisher)

    if use_rviz_str.lower() in ("true", "1"):
        rviz_config = _resolve_rviz_config(rviz_config_str)
        rviz_node = Node(
            package="rviz2",
            executable="rviz2",
            name="rviz2",
            output="screen",
            arguments=["-d", rviz_config] if rviz_config else [],
            parameters=[{"use_sim_time": LaunchConfiguration("use_sim_time")}],
        )
        actions.append(rviz_node)

    return actions


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription([
        DeclareLaunchArgument(
            "use_sim_time",
            default_value="false",
            description="Use simulation (Gazebo) clock if true.",
        ),
        DeclareLaunchArgument(
            "map",
            default_value="",
            description="Full path to map YAML file.",
        ),
        DeclareLaunchArgument(
            "use_rviz",
            default_value="false",
            description="Launch RViz2 alongside navigation.",
        ),
        DeclareLaunchArgument(
            "rviz_config",
            default_value="",
            description="Full path to RViz config file.  Auto-detected if "
                        "empty (tries sentry_nav2 then nav2_bringup default).",
        ),
        DeclareLaunchArgument(
            "start_localization",
            default_value="true",
            description="Start sisyphus_nav AMCL/map_server localization. Set false when an external localization owner publishes map->odom.",
        ),
        DeclareLaunchArgument(
            "start_odom_bridge",
            default_value="true",
            description="Start sisyphus_nav odom_bridge. Set false when sentry_localization pose_adapter owns odom->fake_yaw_base.",
        ),
        DeclareLaunchArgument(
            "start_robot_state_publisher",
            default_value="true",
            description="Start sentry_description RSP from sisyphus_nav. Set false when bringup already starts RSP.",
        ),
        OpaqueFunction(function=_launch_setup),
    ])
