"""Point-LIO 纯里程计坐标下的二维栅格建图链。

Point-LIO/pose_adapter 提供 odom→fake_yaw_base；lio_only 提供恒等 map→odom；
terrain 点云转换为 LaserScan 后由 slam_toolbox 生成 OccupancyGrid。
"""
# pyright: reportMissingImports=false

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def _legacy_projection_condition():
    return IfCondition(PythonExpression([
        "'", LaunchConfiguration("mapping_projection"), "' == 'legacy'",
    ]))


def _expiring_projection_condition():
    return IfCondition(PythonExpression([
        "'", LaunchConfiguration("mapping_projection"), "' == 'expiring'",
    ]))


def _validate_mapping_contract(context):
    projection = LaunchConfiguration("mapping_projection").perform(context)
    strict = LaunchConfiguration("mapping_strict_validity").perform(context).lower() in ("true", "1")
    obstacle_mode = LaunchConfiguration("obstacle_cloud_mode").perform(context)
    support_mode = LaunchConfiguration("obstacle_support_mode").perform(context)
    if projection not in ("legacy", "expiring") or (strict and projection != "expiring"):
        raise RuntimeError("mapping_strict_validity=true 要求 mapping_projection=expiring")
    if obstacle_mode == "filtered" and support_mode == "off":
        raise RuntimeError("obstacle_cloud_mode=filtered 要求 obstacle_support_mode 非 off")
    return []


def generate_launch_description() -> LaunchDescription:
    params_file = LaunchConfiguration("slam_params_file")
    projection_params_file = LaunchConfiguration("projection_params_file")
    expiring_projection_params_file = LaunchConfiguration("expiring_projection_params_file")
    terrain_params_file = LaunchConfiguration("mapping_terrain_params_file")
    obstacle_cloud_mode = LaunchConfiguration("obstacle_cloud_mode")
    obstacle_support_mode = LaunchConfiguration("obstacle_support_mode")

    # 建图和导航共用同一套 Point-LIO/pose_adapter TF 链。mapping 分支只关闭 Nav2
    # 和 bridge，不关闭 localization；slam_toolbox 只生成栅格，不拥有 map->odom。
    localization = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution(
                [FindPackageShare("sentry_localization"), "launch", "localization.launch.py"]
            )
        ),
        launch_arguments={
            "localization_mode": "lio_only",
            "mid360_tag_filter": LaunchConfiguration("mid360_tag_filter"),
            "mid360_self_filter": LaunchConfiguration("mid360_self_filter"),
            "lidar_mount": LaunchConfiguration("lidar_mount"),
            "obstacle_cloud_enabled": PythonExpression([
                "'", obstacle_cloud_mode, "' != 'legacy'",
            ]),
            "obstacle_cloud_max_wait_s": "0.2",
            "obstacle_cloud_max_age_s": "0.3",
        }.items(),
    )

    loam_interface = Node(
        package="loam_interface",
        executable="loam_interface_node",
        name="loam_interface",
        output="screen",
        parameters=[terrain_params_file],
    )
    terrain_analysis = Node(
        package="terrain_analysis",
        executable="terrainAnalysis",
        name="terrain_analysis",
        output="screen",
        parameters=[terrain_params_file,
                    {"strict_validity": LaunchConfiguration("mapping_strict_validity"),
                     "obstacle_cloud_mode": obstacle_cloud_mode,
                     "obstacle_support_mode": obstacle_support_mode}],
    )
    terrain_analysis_ext = Node(
        package="terrain_analysis_ext",
        executable="terrainAnalysisExt",
        name="terrain_analysis_ext",
        output="screen",
        parameters=[terrain_params_file,
                    {"strict_validity": LaunchConfiguration("mapping_strict_validity"),
                     "obstacle_cloud_mode": obstacle_cloud_mode,
                     "obstacle_support_mode": obstacle_support_mode}],
    )

    pointcloud_to_laserscan = Node(
        package="pointcloud_to_laserscan",
        executable="pointcloud_to_laserscan_node",
        name="mapping_pointcloud_to_laserscan",
        output="screen",
        remappings=[("cloud_in", "/terrain_map_ext"), ("scan", "/mapping/scan_raw")],
        parameters=[projection_params_file],
        condition=_legacy_projection_condition(),
    )

    # A 批（task-2026-09-14-near-cloud-software.md §3 A2）：保留有效期的建图投影。
    # 输入 terrain_map_ext 的 t_sec/t_nsec 到期字段与 terrain_map_ext_status 同帧配对；
    # 输出 ExpiringLaserScan。strict_validity 随 mapping_strict_validity 启动时确定，
    # 失败不得静默退回旧有效期语义。
    mapping_projection = Node(
        package="sentry_sensor_pipeline",
        executable="mapping_projection",
        name="mapping_projection",
        output="screen",
        remappings=[
            ("cloud_in", "/terrain_map_ext"),
            ("cloud_status_in", "/terrain_map_ext_status"),
            ("scan_expiring_out", "/mapping/scan_expiring_raw"),
            ("consumer_status", "/mapping/projection_status"),
        ],
        parameters=[
            expiring_projection_params_file,
            {"strict_validity": LaunchConfiguration("mapping_strict_validity")},
        ],
        condition=_expiring_projection_condition(),
    )

    # 首帧和后续帧都应含有效测距；SLAM 已允许按受限时间频率接收静止扫描。
    # legacy 链直通 LaserScan；expiring 链按封装消息出队时重查截止/地面状态后转发。
    scan_gate = Node(
        package="sentry_sensor_pipeline",
        executable="mapping_scan_gate",
        name="mapping_scan_gate",
        output="screen",
        remappings=[
            ("scan_in", "/mapping/scan_raw"),
            ("scan_out", "/mapping/scan"),
            ("expiring_in", "/mapping/scan_expiring_raw"),
            ("expiring_out", "/mapping/scan_expiring"),
            ("consumer_status", "/mapping/scan_gate_status"),
        ],
    )

    slam_toolbox = Node(
        package="slam_toolbox",
        executable="sync_slam_toolbox_node",
        name="slam_toolbox",
        output="screen",
        parameters=[params_file],
        condition=_legacy_projection_condition(),
    )

    # A 批（task-2026-09-14-near-cloud-software.md §3 A2）：有最终采纳检查的 SLAM 适配。
    # 订阅 ExpiringLaserScan（扫描门 expiring_out），在实际采纳点（虚 addScan，
    # 位于内部同步队列出队之后）重查截止时间与地面状态；严格模式不订阅裸
    # LaserScan 话题。节点名保持 slam_toolbox 以复用同一参数文件；map->odom
    # 所有权与 legacy 模式一致（transform_publish_period=0.0，不发布）。
    expiring_slam = Node(
        package="sentry_localization",
        executable="expiring_slam_toolbox",
        name="slam_toolbox",
        output="screen",
        parameters=[params_file,
                    {"strict_validity": LaunchConfiguration("mapping_strict_validity")}],
        remappings=[
            ("expiring_scan", "/mapping/scan_expiring"),
            ("consumer_status", "/mapping/slam_status"),
        ],
        condition=_expiring_projection_condition(),
    )

    rviz = Node(
        package="rviz2",
        executable="rviz2",
        name="mapping_rviz2",
        output="screen",
        condition=IfCondition(LaunchConfiguration("use_rviz")),
        arguments=["-d", PathJoinSubstitution([FindPackageShare("nav2_bringup"), "rviz", "nav2_default_view.rviz"])],
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            "mid360_self_filter", default_value="configured",
            choices=["configured", "off", "chassis_520"],
            description="MID360 self filter; chassis_520 requires inverted_520.",
        ),
        DeclareLaunchArgument(
            "lidar_mount", default_value="legacy", choices=["legacy", "inverted_520"],
        ),
        DeclareLaunchArgument(
            "mid360_tag_filter", default_value="strict",
            choices=["legacy", "reject_adhesion", "strict"],
            description="MID360 CustomMsg quality gate, shared by mapping and navigation.",
        ),
        DeclareLaunchArgument(
            "slam_params_file",
            default_value=PathJoinSubstitution([
                FindPackageShare("sentry_localization"),
                "config",
                "slam_toolbox_lio_mapping.yaml",
            ]),
        ),
        DeclareLaunchArgument(
            "projection_params_file",
            default_value=PathJoinSubstitution([
                FindPackageShare("sentry_localization"),
                "config",
                "mapping_projection.yaml",
            ]),
            description="PointCloud2 to LaserScan projection parameters.",
        ),
        DeclareLaunchArgument(
            "expiring_projection_params_file",
            default_value=PathJoinSubstitution([
                FindPackageShare("sentry_localization"),
                "config",
                "mapping_projection_expiring.yaml",
            ]),
            description="A 批过期感知投影参数（mapping_projection 节点）。",
        ),
        DeclareLaunchArgument("use_rviz", default_value="false"),
        DeclareLaunchArgument(
            "mapping_terrain_params_file",
            default_value=PathJoinSubstitution([
                FindPackageShare("sentry_localization"), "config", "mapping_terrain.yaml",
            ]),
            description="建图专用地形筛选参数，近远场高度语义一致。",
        ),
        DeclareLaunchArgument(
            "mapping_projection",
            default_value="legacy",
            choices=["legacy", "expiring"],
            description=(
                "建图投影分支：legacy = 冻结的 pointcloud_to_laserscan（无有效期）；"
                "expiring = 本仓过期感知投影（A 批，需 terrain A 批输出与状态配对）。"
                "启动时确定，失败不静默退回。"
            ),
        ),
        DeclareLaunchArgument(
            "mapping_strict_validity",
            default_value="false",
            description=(
                "A 批严格门（仅 expiring 投影生效）：过期成员/状态未配对/地面不可用"
                "整帧拒绝。启用前须完成 A3 联合验收。"
            ),
        ),
        DeclareLaunchArgument(
            "obstacle_cloud_mode", default_value="legacy",
            choices=["legacy", "shadow", "filtered"],
            description="Independent obstacle cloud: legacy, shadow comparison, or filtered production input.",
        ),
        DeclareLaunchArgument(
            "obstacle_support_mode", default_value="off",
            choices=["off", "representative", "spatial", "temporal"],
            description="C1/C2/C3 support policy; default off until the full chain is validated.",
        ),
        OpaqueFunction(function=_validate_mapping_contract),
        localization,
        loam_interface,
        terrain_analysis,
        terrain_analysis_ext,
        pointcloud_to_laserscan,
        mapping_projection,
        scan_gate,
        slam_toolbox,
        expiring_slam,
        rviz,
    ])
