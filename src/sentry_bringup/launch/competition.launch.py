"""S2.5 V1 competition.launch.py：mid360 单链全栈编排。

启动序列（默认）：
1. RSP（sentry_description）—— URDF TF
2. sentry_frame_adapter.cmd_vel_adapter —— fake_yaw_base 速度旋转到 big_yaw_link
3. livox_ros_driver2 —— Mid360 驱动（slam=False 默认开；slam=True 也要点云源）
4. sentry_sensor_pipeline.mid360_pipeline —— 规范化 + 健康监控
5. sentry_localization.localization —— Point-LIO + pose_adapter + small_gicp（仅 slam=false）
6. sisyphus_nav.sisyphus_bringup —— Nav2 lifecycle（仅 slam=false，内部 localization/odom_bridge/RSP 禁用）
7. sentry_bridge —— 比赛串口（默认 mock）

slam=true 时省略 5+6，启用 slam_toolbox 同步建图（S2.F 阶段补，本 launch 当前 placeholder）。
S2 阶段决策默认关闭（start_legacy_decision=false），仅占位。
"""
# pyright: reportMissingImports=false, reportAttributeAccessIssue=false

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    GroupAction,
    IncludeLaunchDescription,
)
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description() -> LaunchDescription:
    args = [
        DeclareLaunchArgument("world", default_value="corridor"),
        DeclareLaunchArgument("mode", default_value="reality"),
        DeclareLaunchArgument("slam", default_value="false"),
        DeclareLaunchArgument("use_serial", default_value="false"),
        DeclareLaunchArgument("mock_serial", default_value="true"),
        DeclareLaunchArgument("use_odin", default_value="false"),
        DeclareLaunchArgument("use_rviz", default_value="true"),
        DeclareLaunchArgument("start_legacy_decision", default_value="false"),
        DeclareLaunchArgument(
            "livox_topic", default_value="/livox/lidar",
            description="Raw livox driver output topic (subscribed by sensor_pipeline).",
        ),
    ]

    slam = LaunchConfiguration("slam")
    use_rviz = LaunchConfiguration("use_rviz")

    rsp_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution(
                [FindPackageShare("sentry_description"), "launch", "robot_state_publisher.launch.py"]
            )
        )
    )

    cmd_vel_adapter = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution(
                [FindPackageShare("sentry_frame_adapter"), "launch", "cmd_vel_adapter.launch.py"]
            )
        )
    )

    sensor_pipeline = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution(
                [FindPackageShare("sentry_sensor_pipeline"), "launch", "mid360_pipeline.launch.py"]
            )
        ),
        launch_arguments={
            "input_cloud_topic": LaunchConfiguration("livox_topic"),
        }.items(),
    )

    livox_driver = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution(
                [FindPackageShare("sentry_sensor_pipeline"), "launch", "livox_driver.launch.py"]
            )
        ),
    )

    localization_group = GroupAction(
        condition=UnlessCondition(slam),
        actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    PathJoinSubstitution(
                        [FindPackageShare("sentry_localization"), "launch", "localization.launch.py"]
                    )
                ),
                launch_arguments={
                    "world": LaunchConfiguration("world"),
                    "mode": LaunchConfiguration("mode"),
                }.items(),
            ),
        ],
    )

    nav2_group = GroupAction(
        condition=UnlessCondition(slam),
        actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    PathJoinSubstitution(
                        [FindPackageShare("sisyphus_nav"), "launch", "sisyphus_bringup.launch.py"]
                    )
                ),
                launch_arguments={
                    "use_rviz": use_rviz,
                    "start_localization": "false",
                    "start_odom_bridge": "false",
                    "start_robot_state_publisher": "false",
                }.items(),
            ),
        ],
    )

    bridge_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution(
                [FindPackageShare("sentry_bridge"), "launch", "sentry_bridge.launch.py"]
            )
        ),
        launch_arguments={
            "use_serial": LaunchConfiguration("use_serial"),
            "mock_serial": LaunchConfiguration("mock_serial"),
        }.items(),
    )

    legacy_decision = Node(
        package="sentry_decision",
        executable="sentry_decision_node",
        name="sentry_decision",
        output="screen",
        condition=IfCondition(LaunchConfiguration("start_legacy_decision")),
    )

    slam_placeholder = Node(
        package="rclcpp_components",
        executable="component_container_isolated",
        name="slam_placeholder",
        output="screen",
        condition=IfCondition(slam),
        parameters=[{"note": "S2.F TODO: 接 slam_toolbox 同步建图"}],
    )

    return LaunchDescription(
        [
            *args,
            rsp_launch,
            cmd_vel_adapter,
            livox_driver,
            sensor_pipeline,
            localization_group,
            nav2_group,
            bridge_launch,
            legacy_decision,
            slam_placeholder,
        ]
    )
