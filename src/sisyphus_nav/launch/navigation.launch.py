# pyright: reportMissingImports=false, reportAttributeAccessIssue=false

"""Nav2 lifecycle nodes for sisyphus_nav.

Starts controller_server, planner_server, behavior_server, bt_navigator,
smoother_server, waypoint_follower, and the navigation lifecycle manager.

Controller output is remapped: /cmd_vel -> /cmd_vel_nav2_result per the
ITL_SentryNav interface contract (sentry_frame_adapter consumes
cmd_vel_nav2_result downstream).
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.descriptions import ParameterFile
from launch_ros.substitutions import FindPackageShare
from sentry_config.launch import CheckedValidationFile

LIFECYCLE_NODES = [
    "controller_server",
    "planner_server",
    "behavior_server",
    "bt_navigator",
    "smoother_server",
    "waypoint_follower",
]


def generate_launch_description() -> LaunchDescription:
    use_sim_time = LaunchConfiguration("use_sim_time")
    params_file = LaunchConfiguration("params_file")
    legacy_nav_validation = LaunchConfiguration("legacy_nav_validation")
    validation_override_file = CheckedValidationFile(PathJoinSubstitution([
        FindPackageShare("sisyphus_nav"),
        "config",
        "nav2_legacy_validation_overrides.yaml",
    ]))
    controller_kwargs = {
        "package": "nav2_controller",
        "executable": "controller_server",
        "name": "controller_server",
        "output": "screen",
        "remappings": [("cmd_vel", "cmd_vel_nav2_result")],
    }

    return LaunchDescription([
        # ── Launch arguments ──────────────────────────────────────────
        DeclareLaunchArgument(
            "use_sim_time",
            default_value="false",
            description="Use simulation (Gazebo) clock if true.",
        ),
        DeclareLaunchArgument(
            "map",
            default_value="",
            description="Full path to map YAML file (unused by navigation "
                        "nodes directly; forwarded for consistency).",
        ),
        DeclareLaunchArgument(
            "params_file",
            default_value=PathJoinSubstitution([
                FindPackageShare("sisyphus_nav"),
                "config",
                "nav2_params.yaml",
            ]),
            description="Full path to the Nav2 parameters YAML file.",
        ),
        DeclareLaunchArgument(
            "legacy_nav_validation",
            default_value="false",
            description="启用临时仅检查 XY 的 GoalChecker 和低速控制器覆盖。",
        ),

        # ── Nav2 lifecycle nodes ─────────────────────────────────────
        Node(
            parameters=[
                ParameterFile(params_file, allow_substs=True),
                {"use_sim_time": use_sim_time},
            ],
            condition=UnlessCondition(legacy_nav_validation),
            **controller_kwargs,
        ),
        Node(
            parameters=[
                ParameterFile(params_file, allow_substs=True),
                ParameterFile(validation_override_file, allow_substs=True),
                {"use_sim_time": use_sim_time},
            ],
            condition=IfCondition(legacy_nav_validation),
            **controller_kwargs,
        ),
        Node(
            package="nav2_planner",
            executable="planner_server",
            name="planner_server",
            output="screen",
            parameters=[ParameterFile(params_file, allow_substs=True), {"use_sim_time": use_sim_time}],
        ),
        Node(
            package="nav2_behaviors",
            executable="behavior_server",
            name="behavior_server",
            output="screen",
            parameters=[ParameterFile(params_file, allow_substs=True), {"use_sim_time": use_sim_time}],
            remappings=[("cmd_vel", "cmd_vel_nav2_result")],
        ),
        Node(
            package="nav2_bt_navigator",
            executable="bt_navigator",
            name="bt_navigator",
            output="screen",
            parameters=[ParameterFile(params_file, allow_substs=True), {"use_sim_time": use_sim_time}],
        ),
        Node(
            package="nav2_smoother",
            executable="smoother_server",
            name="smoother_server",
            output="screen",
            parameters=[ParameterFile(params_file, allow_substs=True), {"use_sim_time": use_sim_time}],
        ),
        Node(
            package="nav2_waypoint_follower",
            executable="waypoint_follower",
            name="waypoint_follower",
            output="screen",
            parameters=[ParameterFile(params_file, allow_substs=True), {"use_sim_time": use_sim_time}],
        ),
        # ── Lifecycle manager ────────────────────────────────────────
        Node(
            package="nav2_lifecycle_manager",
            executable="lifecycle_manager",
            name="lifecycle_manager_navigation",
            output="screen",
            parameters=[{
                "autostart": True,
                "node_names": LIFECYCLE_NODES,
                "use_sim_time": use_sim_time,
            }],
        ),
    ])
