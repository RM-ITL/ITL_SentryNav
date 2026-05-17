"""Launch sentry_localization: Point-LIO + small_gicp + odom_bridge.

启动序列：
1. Point-LIO node（订阅 /sensor/mid360/cloud + /sensor/mid360/imu，发布 /aft_mapped_to_init + odom→aft_mapped TF）
2. odom_bridge node（订阅 /aft_mapped_to_init，发布 odom→fake_yaw_base TF + 重命名 Odometry）
3. small_gicp_relocalization node（订阅累积点云 + PCD 先验地图，发布 map→odom TF，已 fork 修复 P0 时间戳）

接口契约：
- `map → odom` owner = small_gicp_relocalization
- `odom → fake_yaw_base` owner = odom_bridge（由 sentry_localization 启动，复用 sisyphus_nav 已有实现）
- 所有 TF 时间戳追 Point-LIO 的 lidar_end_time（修复 P0）
"""
# pyright: reportMissingImports=false, reportAttributeAccessIssue=false

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    pkg_share = get_package_share_directory("sentry_localization")

    declare_world = DeclareLaunchArgument(
        "world",
        default_value="corridor",
        description="Map/PCD stem name (e.g. corridor, rmul, rmuc).",
    )
    declare_mode = DeclareLaunchArgument(
        "mode",
        default_value="reality",
        description="reality or simulation; selects subdirectory for maps and pcd.",
    )
    declare_point_lio_cfg = DeclareLaunchArgument(
        "point_lio_cfg",
        default_value=PathJoinSubstitution([pkg_share, "config", "point_lio_mid360.yaml"]),
        description="Point-LIO config yaml.",
    )
    declare_map_frame = DeclareLaunchArgument("map_frame", default_value="map")
    declare_odom_frame = DeclareLaunchArgument("odom_frame", default_value="odom")
    declare_base_frame = DeclareLaunchArgument(
        "base_frame",
        default_value="fake_yaw_base",
        description="Nav2 主 base frame；与接口契约一致。",
    )
    declare_lidar_frame = DeclareLaunchArgument(
        "lidar_frame",
        default_value="mid360_frame",
        description="LiDAR 原生 frame；与 sentry_description URDF 一致。",
    )
    declare_input_cloud_topic = DeclareLaunchArgument(
        "input_cloud_topic",
        default_value="cloud_registered",
        description="GICP 输入累积点云 topic（Point-LIO 输出）。",
    )
    declare_input_odom_topic = DeclareLaunchArgument(
        "input_odom_topic",
        default_value="/aft_mapped_to_init",
        description="Point-LIO 输出的 Odometry topic。",
    )

    world = LaunchConfiguration("world")
    mode = LaunchConfiguration("mode")
    point_lio_cfg = LaunchConfiguration("point_lio_cfg")
    map_frame = LaunchConfiguration("map_frame")
    odom_frame = LaunchConfiguration("odom_frame")
    base_frame = LaunchConfiguration("base_frame")
    lidar_frame = LaunchConfiguration("lidar_frame")
    input_cloud_topic = LaunchConfiguration("input_cloud_topic")
    input_odom_topic = LaunchConfiguration("input_odom_topic")

    prior_pcd = PathJoinSubstitution([pkg_share, "pcd", mode, [world, ".pcd"]])

    remappings = [("/tf", "tf"), ("/tf_static", "tf_static")]

    point_lio_node = Node(
        package="point_lio",
        executable="pointlio_mapping",
        name="point_lio",
        output="screen",
        parameters=[point_lio_cfg],
        remappings=remappings,
    )

    odom_bridge_node = Node(
        package="sisyphus_nav",
        executable="odom_bridge",
        name="odom_bridge",
        output="screen",
        remappings=[
            *remappings,
            ("~/input_odom", input_odom_topic),
            ("~/output_odom", "/odom/lidar"),
        ],
    )

    gicp_node = Node(
        package="small_gicp_relocalization",
        executable="small_gicp_relocalization_node",
        name="small_gicp_relocalization",
        output="screen",
        remappings=remappings,
        parameters=[
            {
                "num_threads": 4,
                "num_neighbors": 10,
                "global_leaf_size": 0.25,
                "registered_leaf_size": 0.25,
                "max_dist_sq": 1.0,
                "map_frame": map_frame,
                "odom_frame": odom_frame,
                "base_frame": odom_frame,  # GICP 内部用，与 fake_yaw_base 区分
                "robot_base_frame": base_frame,
                "lidar_frame": lidar_frame,
                "prior_pcd_file": prior_pcd,
                "input_cloud_topic": input_cloud_topic,
                "tf_publish_with_odom_stamp": True,  # S2.B fork P0 修复
            }
        ],
    )

    return LaunchDescription(
        [
            declare_world,
            declare_mode,
            declare_point_lio_cfg,
            declare_map_frame,
            declare_odom_frame,
            declare_base_frame,
            declare_lidar_frame,
            declare_input_cloud_topic,
            declare_input_odom_topic,
            point_lio_node,
            odom_bridge_node,
            gicp_node,
        ]
    )
