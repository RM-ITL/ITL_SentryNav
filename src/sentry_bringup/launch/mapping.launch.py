"""Point-LIO 纯里程计坐标下的二维栅格建图链。

Point-LIO/pose_adapter 提供 odom→fake_yaw_base；lio_only 提供恒等 map→odom；
terrain 点云转换为 LaserScan 后由 slam_toolbox 生成 OccupancyGrid。
"""
# pyright: reportMissingImports=false

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description() -> LaunchDescription:
    params_file = LaunchConfiguration("slam_params_file")
    projection_params_file = LaunchConfiguration("projection_params_file")
    terrain_params_file = LaunchConfiguration("mapping_terrain_params_file")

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
        parameters=[terrain_params_file],
    )
    terrain_analysis_ext = Node(
        package="terrain_analysis_ext",
        executable="terrainAnalysisExt",
        name="terrain_analysis_ext",
        output="screen",
        parameters=[terrain_params_file],
    )

    pointcloud_to_laserscan = Node(
        package="pointcloud_to_laserscan",
        executable="pointcloud_to_laserscan_node",
        name="mapping_pointcloud_to_laserscan",
        output="screen",
        remappings=[("cloud_in", "/terrain_map_ext"), ("scan", "/mapping/scan_raw")],
        parameters=[projection_params_file],
    )

    # 首帧和后续帧都应含有效测距；SLAM 已允许按受限时间频率接收静止扫描。
    scan_gate = Node(
        package="sentry_sensor_pipeline",
        executable="mapping_scan_gate",
        name="mapping_scan_gate",
        output="screen",
        parameters=[PathJoinSubstitution([
            FindPackageShare('sentry_sensor_pipeline'), 'config', 'mapping_scan_gate.yaml'])],
        remappings=[("scan_in", "/mapping/scan_raw"), ("scan_out", "/mapping/scan")],
    )

    slam_toolbox = Node(
        package="slam_toolbox",
        executable="sync_slam_toolbox_node",
        name="slam_toolbox",
        output="screen",
        parameters=[params_file],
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
            choices=["configured", "off", "chassis_520", "chassis_520_near"],
            description="MID360 self filter; chassis_520/chassis_520_near require inverted_520.",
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
        DeclareLaunchArgument("use_rviz", default_value="false"),
        DeclareLaunchArgument(
            "mapping_terrain_params_file",
            default_value=PathJoinSubstitution([
                FindPackageShare("sentry_localization"), "config", "mapping_terrain.yaml",
            ]),
            description="建图专用地形筛选参数，近远场高度语义一致。",
        ),
        localization,
        loam_interface,
        terrain_analysis,
        terrain_analysis_ext,
        pointcloud_to_laserscan,
        scan_gate,
        slam_toolbox,
        rviz,
    ])
