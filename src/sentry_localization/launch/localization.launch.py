"""Launch sentry_localization: Point-LIO + pose_adapter + small_gicp.

启动序列：
1. Point-LIO node（订阅 /livox/lidar + /livox/imu，发布 /aft_mapped_to_init；原生 TF 由配置关闭）
2. pose_adapter node（订阅 /aft_mapped_to_init，同源发布 odom→fake_yaw_base 与 fake_yaw_base→big_yaw_link）
3. small_gicp_relocalization node（订阅累积点云 + PCD 先验地图，发布 map→odom TF，已 fork 修复 P0 时间戳）

接口契约：
- `map → odom` owner = small_gicp_relocalization
- `odom → fake_yaw_base` 与 `fake_yaw_base → big_yaw_link` owner = pose_adapter
- 所有 TF 时间戳追 Point-LIO 的 lidar_end_time（修复 P0）
"""
# pyright: reportMissingImports=false, reportAttributeAccessIssue=false

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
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
    declare_big_yaw_frame = DeclareLaunchArgument(
        "big_yaw_frame",
        default_value="big_yaw_link",
        description="大 yaw 刚体 frame；pose_adapter 发布 fake_yaw_base→big_yaw_link。",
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
    big_yaw_frame = LaunchConfiguration("big_yaw_frame")
    input_cloud_topic = LaunchConfiguration("input_cloud_topic")
    input_odom_topic = LaunchConfiguration("input_odom_topic")

    prior_pcd = PathJoinSubstitution(
        [pkg_share, "pcd", mode, PythonExpression(["'", world, ".pcd'"])]
    )

    remappings = [("/tf", "tf"), ("/tf_static", "tf_static")]

    point_lio_node = Node(
        package="point_lio",
        executable="pointlio_mapping",
        name="point_lio",
        output="screen",
        parameters=[point_lio_cfg],
        remappings=remappings,
    )

    pose_adapter_node = Node(
        package="sentry_localization",
        executable="pose_adapter_node",
        name="pose_adapter",
        output="screen",
        remappings=remappings,
        parameters=[
            {
                "input_odom_topic": input_odom_topic,
                "output_odom_topic": "/odom",
                "health_topic": "/localization/status",
                "odom_frame": odom_frame,
                "fake_base_frame": base_frame,
                "big_yaw_frame": big_yaw_frame,
                "lio_body_frame": lidar_frame,
                "z_offset": 0.20,
            }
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
            declare_big_yaw_frame,
            declare_input_cloud_topic,
            declare_input_odom_topic,
            point_lio_node,
            pose_adapter_node,
            gicp_node,
        ]
    )
