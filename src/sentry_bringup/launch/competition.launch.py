"""S2.5 V1 competition.launch.py：mid360 单链全栈编排。

启动序列（默认）：
1. RSP（sentry_description）—— URDF TF
2. sentry_frame_adapter.cmd_vel_adapter —— fake_yaw_base 速度旋转到 big_yaw_link
3. livox_ros_driver2 —— Mid360 驱动（slam=False 默认开；slam=True 也要点云源）
4. sentry_sensor_pipeline.mid360_pipeline —— 规范化 + 健康监控
5. sentry_localization.localization —— Point-LIO + pose_adapter + map→odom owner（仅 slam=false）
6. sisyphus_nav.sisyphus_bringup —— Nav2 lifecycle（仅 slam=false，内部 localization/odom_bridge/RSP 禁用）
7. sentry_bridge —— 比赛串口（默认 mock）

slam=true 时启用 Point-LIO 纯里程计坐标下的 slam_toolbox 二维栅格建图，不启动 Nav2 控制链。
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
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description() -> LaunchDescription:
    args = [
        # 默认必须指向 sentry_localization/maps/<mode>/ 下真实存在的地图 stem。
        # 旧默认 "corridor" 在仓内没有对应 yaml/pgm，use_static_map 默认 true 时
        # map_server 会拿不到地图而无法 activate，整个 Nav2 lifecycle 卡住。
        DeclareLaunchArgument("world", default_value="full_test_20260719"),
        DeclareLaunchArgument("mode", default_value="reality"),
        DeclareLaunchArgument("slam", default_value="false"),
        DeclareLaunchArgument(
            "use_static_map",
            default_value="true",
            description="Navigation mode: load world.yaml into Nav2 static layer without starting AMCL.",
        ),
        DeclareLaunchArgument("use_serial", default_value="false"),
        DeclareLaunchArgument("mock_serial", default_value="true"),
        DeclareLaunchArgument(
            "start_bridge",
            default_value="true",
            description=(
                "是否启动正式 sentry_bridge；仅当隔离的旧协议桥独占串口时关闭。"
            ),
        ),
        DeclareLaunchArgument(
            "cmd_vel_output_topic",
            default_value="/cmd_vel",
            description=(
                "big_yaw_link 速度输出；旧协议验证时重映射到 /validation。"
            ),
        ),
        DeclareLaunchArgument(
            "legacy_nav_validation",
            default_value="false",
            description="是否启用临时仅检查 XY 的 GoalChecker 和低速 MPPI 覆盖。",
        ),
        DeclareLaunchArgument("use_odin", default_value="false"),
        DeclareLaunchArgument("use_rviz", default_value="true"),
        DeclareLaunchArgument(
            "localization_mode",
            default_value="lio_only",
            description="relocalization: small_gicp + PCD; lio_only: identity map->odom without PCD.",
        ),
        DeclareLaunchArgument("start_terrain_obstacles", default_value="true"),
        DeclareLaunchArgument(
            "nav2_params_file",
            default_value="",
            description="Optional Nav2 params override. Empty lets sisyphus_bringup select its default/profile params.",
        ),
        DeclareLaunchArgument("start_legacy_decision", default_value="false"),
        DeclareLaunchArgument(
            "livox_topic", default_value="/livox/lidar/pointcloud",
            description="Livox PointCloud2 side output used by sensor health/normalization.",
        ),
    ]

    slam = LaunchConfiguration("slam")
    use_rviz = LaunchConfiguration("use_rviz")
    map_yaml = PathJoinSubstitution([
        FindPackageShare("sentry_localization"),
        "maps",
        LaunchConfiguration("mode"),
        PythonExpression(["'", LaunchConfiguration("world"), ".yaml'"]),
    ])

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
        ),
        launch_arguments={
            "output_cmd_vel_topic": LaunchConfiguration("cmd_vel_output_topic"),
        }.items(),
        condition=UnlessCondition(slam),
    )

    sensor_pipeline = GroupAction(
        scoped=True,
        actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    PathJoinSubstitution(
                        [
                            FindPackageShare("sentry_sensor_pipeline"),
                            "launch",
                            "mid360_pipeline.launch.py",
                        ]
                    )
                ),
                launch_arguments={
                    "input_cloud_topic": LaunchConfiguration("livox_topic"),
                }.items(),
            ),
        ],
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
                    "localization_mode": LaunchConfiguration("localization_mode"),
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
                    "params_file": LaunchConfiguration("nav2_params_file"),
                    "start_terrain_obstacles": LaunchConfiguration("start_terrain_obstacles"),
                    "start_localization": "false",
                    "start_map_server": LaunchConfiguration("use_static_map"),
                    "map": map_yaml,
                    "start_odom_bridge": "false",
                    "start_robot_state_publisher": "false",
                    "legacy_nav_validation": LaunchConfiguration(
                        "legacy_nav_validation"
                    ),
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
        condition=IfCondition(LaunchConfiguration("start_bridge")),
    )

    bridge_group = GroupAction(
        condition=UnlessCondition(slam),
        actions=[bridge_launch],
    )

    # legacy sentry_decision 发布 example_interfaces/Float32 的 cmd_spin，而本仓契约
    # （NAVIGATION_INTERFACE §3.2）要求 std_msgs/Float64，且状态机只在状态切换时发一次，
    # 远低于 cmd_vel_adapter 的 spin_timeout。这里把它 remap 到 cmd_spin_legacy，
    # 由 cmd_spin_bridge 完成类型转换 + 定频重发，上游 symlink 包保持只读。
    legacy_decision = Node(
        package="sentry_decision",
        executable="sentry_decision_node",
        name="sentry_decision",
        output="screen",
        remappings=[("cmd_spin", "cmd_spin_legacy")],
        condition=IfCondition(LaunchConfiguration("start_legacy_decision")),
    )

    legacy_cmd_spin_bridge = Node(
        package="sentry_frame_adapter",
        executable="cmd_spin_bridge_node",
        name="cmd_spin_bridge",
        output="screen",
        parameters=[
            {
                "input_topic": "cmd_spin_legacy",
                "output_topic": "cmd_spin",
                "input_timeout_s": 1.0,
                "publish_rate_hz": 20.0,
            }
        ],
        condition=IfCondition(LaunchConfiguration("start_legacy_decision")),
    )

    mapping_group = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution(
                [FindPackageShare("sentry_bringup"), "launch", "mapping.launch.py"]
            )
        ),
        condition=IfCondition(slam),
        launch_arguments={"use_rviz": use_rviz}.items(),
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
            bridge_group,
            legacy_decision,
            legacy_cmd_spin_bridge,
            mapping_group,
        ]
    )
