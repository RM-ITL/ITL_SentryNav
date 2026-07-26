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

    localization = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution(
                [FindPackageShare("sentry_localization"), "launch", "localization.launch.py"]
            )
        ),
        launch_arguments={"localization_mode": "lio_only"}.items(),
    )

    loam_interface = Node(
        package="loam_interface",
        executable="loam_interface_node",
        name="loam_interface",
        output="screen",
        parameters=[PathJoinSubstitution([FindPackageShare("sisyphus_nav"), "config", "nav2_params_terrain.yaml"])],
    )
    terrain_analysis = Node(
        package="terrain_analysis",
        executable="terrainAnalysis",
        name="terrain_analysis",
        output="screen",
        parameters=[PathJoinSubstitution([FindPackageShare("sisyphus_nav"), "config", "nav2_params_terrain.yaml"])],
    )
    terrain_analysis_ext = Node(
        package="terrain_analysis_ext",
        executable="terrainAnalysisExt",
        name="terrain_analysis_ext",
        output="screen",
        parameters=[PathJoinSubstitution([FindPackageShare("sisyphus_nav"), "config", "nav2_params_terrain.yaml"])],
    )

    pointcloud_to_laserscan = Node(
        package="pointcloud_to_laserscan",
        executable="pointcloud_to_laserscan_node",
        name="mapping_pointcloud_to_laserscan",
        output="screen",
        remappings=[("cloud_in", "/terrain_map_ext"), ("scan", "/mapping/scan")],
        parameters=[projection_params_file],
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
        DeclareLaunchArgument("use_rviz", default_value="true"),
        localization,
        loam_interface,
        terrain_analysis,
        terrain_analysis_ext,
        pointcloud_to_laserscan,
        slam_toolbox,
        rviz,
    ])
