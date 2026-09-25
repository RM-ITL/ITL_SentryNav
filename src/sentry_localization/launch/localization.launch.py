"""Launch sentry_localization: Point-LIO + pose_adapter + optional relocalization.

启动序列：
1. Point-LIO node（订阅 /livox/lidar + /sensor/mid360/imu，发布 /aft_mapped_to_init；原生 TF 由配置关闭）
2. pose_adapter node（订阅 /aft_mapped_to_init，同源发布 odom→fake_yaw_base 与 fake_yaw_base→big_yaw_link）
3. relocalization 模式：small_gicp_relocalization 订阅累积点云 + PCD 先验地图，发布 map→odom TF
4. lio_only 模式：不启动 small_gicp，发布恒等 map→odom 静态 TF，用于无 PCD 的纯 LIO 闭环验证

接口契约：
- `map → odom` owner = small_gicp_relocalization（relocalization）或 static_transform_publisher（lio_only）
- `odom → fake_yaw_base` 与 `fake_yaw_base → big_yaw_link` owner = pose_adapter
- 所有 TF 时间戳追 Point-LIO 的 lidar_end_time（修复 P0）
"""
# pyright: reportMissingImports=false, reportAttributeAccessIssue=false

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import LaunchConfigurationEquals
from launch.substitutions import (
    LaunchConfiguration,
    PathJoinSubstitution,
    PythonExpression,
)
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description() -> LaunchDescription:
    pkg_share = get_package_share_directory("sentry_localization")

    declare_world = DeclareLaunchArgument(
        "world",
        default_value="full_test_20260719",
        description="Map/PCD stem name under maps/<mode>/ and pcd/<mode>/.",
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
    declare_mid360_tag_filter = DeclareLaunchArgument(
        "mid360_tag_filter",
        default_value="strict",
        choices=["legacy", "reject_adhesion", "strict"],
        description="MID360 CustomMsg quality gate before stride sampling; restart to switch.",
    )
    declare_mid360_self_filter = DeclareLaunchArgument(
        "mid360_self_filter", default_value="configured",
        choices=["configured", "off", "chassis_520"],
        description="configured: follow Point-LIO YAML; off: disable; chassis_520: measured chassis envelope.",
    )
    declare_lidar_mount = DeclareLaunchArgument(
        "lidar_mount", default_value="legacy", choices=["legacy", "inverted_520"],
        description="Mount preset; chassis_520 self filter requires inverted_520.",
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
    declare_lio_body_frame = DeclareLaunchArgument(
        "lio_body_frame",
        default_value="mid360_imu_frame",
        description="Point-LIO /aft_mapped_to_init 的 body frame；Mid360 内置 IMU frame。",
    )
    declare_expected_lio_parent_frame_id = DeclareLaunchArgument(
        "expected_lio_parent_frame_id",
        default_value="camera_init",
        description="Point-LIO Odometry header.frame_id；消息语义标签，不是本项目 TF 边。",
    )
    declare_expected_lio_child_frame_id = DeclareLaunchArgument(
        "expected_lio_child_frame_id",
        default_value="body",
        description="Point-LIO Odometry child_frame_id；由 pose_adapter 映射到 lio_body_frame。",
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
    declare_localization_mode = DeclareLaunchArgument(
        "localization_mode",
        default_value="lio_only",
        description="定位模式：relocalization 使用 small_gicp + PCD；lio_only 使用恒等 map->odom。",
    )
    # ⚠ 2026-08-05 补。此前本 launch **完全没有这个参数**，而 sentry_simulation 的
    # simulation_bringup 一直在传 `use_sim_time: "true"` —— ROS 2 launch 对未声明的
    # 参数静默忽略，所以等于没传。
    #
    # 后果：pose_adapter 的 use_sim_time 保持 False，它用 wall time 判断 LIO 消息的
    # 新鲜度，而消息戳是 sim time（从 0 开始），两者差 17 亿秒，于是**永远误报
    # `lio odom timeout`、/localization/status 恒 degraded**（实测 /aft_mapped_to_init
    # 59 Hz、/odom 91 Hz，数据其实完全正常）。
    #
    # TF 内容不受影响：红线 7 要求派生数据继承输入戳，pose_adapter 发 TF 用的是 LIO
    # 消息自己的戳、不用 now()。now() 只出现在状态心跳与新鲜度判定里，而那正是被
    # 时间基准错配打中的两处。
    #
    # 这个缺陷长期没被发现，正是因为四路 health/status 全仓零订阅者 —— 没人看，
    # 所以恒 degraded 也没人知道。
    declare_use_sim_time = DeclareLaunchArgument(
        "use_sim_time",
        default_value="false",
        description="仿真时用 true；实车保持 false。必须传到本 launch 的全部四个节点。",
    )
    declare_initialize_gyro_bias = DeclareLaunchArgument(
        "initialize_gyro_bias",
        default_value="false",
        description=(
            "仅供同输入 bag A/B：用静止初始化窗口 mean_gyr 初始化 Point-LIO bg；"
            "生产默认 false。"
        ),
    )
    declare_obstacle_cloud_enabled = DeclareLaunchArgument(
        "obstacle_cloud_enabled",
        default_value="false",
        description="Enable the independent provenance obstacle cloud branch; default disabled.",
    )
    declare_obstacle_cloud_max_wait_s = DeclareLaunchArgument(
        "obstacle_cloud_max_wait_s", default_value="0.2",
        description="Maximum wait for a complete obstacle trajectory pair.",
    )
    declare_obstacle_cloud_max_age_s = DeclareLaunchArgument(
        "obstacle_cloud_max_age_s", default_value="0.3",
        description="Maximum age of a fine obstacle frame at Point-LIO output.",
    )

    # 发散检测阈值。2026-08-12 之前这五个参数只在节点里 declare_parameter，没有任何
    # launch/yaml 出口 —— 现场想调也调不了。默认值由 2026-08-09 四轮碰撞实验标定，
    # 三道门各自的依据强度不一样，见 divergence_detector.hpp 的类注释第 3 条。
    # ⚠ 触发后**锁存**，只能由 `~/reset_divergence` 解除；语义见
    # sentry_bringup/LAUNCH_ARGS.md。任一门置 0 即关闭该门（仅用于隔离实验）。
    declare_divergence_max_speed_mps = DeclareLaunchArgument(
        "divergence_max_speed_mps",
        default_value="5.0",
        description="LIO 相邻帧位移速度上限(m/s)，超限连续 N 帧判发散。0 关闭该门。",
    )
    declare_divergence_speed_hits = DeclareLaunchArgument(
        "divergence_speed_hits",
        default_value="2",
        description="连续多少帧超速才判发散。1 帧可能是野值，2 帧代价 0.1 s。",
    )
    declare_divergence_max_abs_z_m = DeclareLaunchArgument(
        "divergence_max_abs_z_m",
        default_value="3.0",
        description="相对首帧的 |z| 上限(m)。地面机器人。0 关闭该门。",
    )
    declare_divergence_max_range_m = DeclareLaunchArgument(
        "divergence_max_range_m",
        default_value="100.0",
        description="相对 LIO 原点的距离上限(m)，慢漂出兜底。0 关闭该门。",
    )
    declare_divergence_latch = DeclareLaunchArgument(
        "divergence_latch",
        default_value="true",
        description="发散后是否锁存。默认 true；置 false 会在位姿看似正常时报回 healthy。",
    )

    world = LaunchConfiguration("world")
    mode = LaunchConfiguration("mode")
    point_lio_cfg = LaunchConfiguration("point_lio_cfg")
    map_frame = LaunchConfiguration("map_frame")
    odom_frame = LaunchConfiguration("odom_frame")
    base_frame = LaunchConfiguration("base_frame")
    lidar_frame = LaunchConfiguration("lidar_frame")
    lio_body_frame = LaunchConfiguration("lio_body_frame")
    expected_lio_parent_frame_id = LaunchConfiguration("expected_lio_parent_frame_id")
    expected_lio_child_frame_id = LaunchConfiguration("expected_lio_child_frame_id")
    big_yaw_frame = LaunchConfiguration("big_yaw_frame")
    input_cloud_topic = LaunchConfiguration("input_cloud_topic")
    input_odom_topic = LaunchConfiguration("input_odom_topic")
    use_sim_time = LaunchConfiguration("use_sim_time")
    initialize_gyro_bias = LaunchConfiguration("initialize_gyro_bias")
    obstacle_cloud_enabled = LaunchConfiguration("obstacle_cloud_enabled")
    obstacle_cloud_max_wait_s = LaunchConfiguration("obstacle_cloud_max_wait_s")
    obstacle_cloud_max_age_s = LaunchConfiguration("obstacle_cloud_max_age_s")
    divergence_max_speed_mps = LaunchConfiguration("divergence_max_speed_mps")
    divergence_speed_hits = LaunchConfiguration("divergence_speed_hits")
    divergence_max_abs_z_m = LaunchConfiguration("divergence_max_abs_z_m")
    divergence_max_range_m = LaunchConfiguration("divergence_max_range_m")
    divergence_latch = LaunchConfiguration("divergence_latch")

    prior_pcd = PathJoinSubstitution(
        [pkg_share, "pcd", mode, PythonExpression(["'", world, ".pcd'"])]
    )

    remappings = [("/tf", "tf"), ("/tf_static", "tf_static")]

    def point_lio_setup(context):
        # Resolve the optional overlay without copying the full localization YAML.
        profile = LaunchConfiguration("mid360_self_filter").perform(context)
        parameters = [point_lio_cfg]
        if profile == "chassis_520":
            if LaunchConfiguration("lidar_mount").perform(context) != "inverted_520":
                raise RuntimeError("chassis_520 自车过滤只适用于 lidar_mount:=inverted_520")
            profile_file = Path(pkg_share) / "config" / "self_filter_chassis_520.yaml"
            if not profile_file.is_file():
                raise RuntimeError(f"自车过滤配置未安装：{profile_file}")
            parameters.append(str(profile_file))
        elif profile == "off":
            parameters.append({"preprocess.self_filter_enable": False})
        elif profile != "configured":
            raise RuntimeError("mid360_self_filter 必须是 configured、off 或 chassis_520")
        # Explicit launch overrides remain last, including the independent quality rule.
        parameters.append({
            "use_sim_time": use_sim_time,
            "preprocess.mid360_tag_filter": ParameterValue(
                LaunchConfiguration("mid360_tag_filter"), value_type=str
            ),
            "mapping.initialize_gyro_bias": ParameterValue(
                initialize_gyro_bias, value_type=bool
            ),
            "obstacle_cloud.enabled": ParameterValue(
                obstacle_cloud_enabled, value_type=bool
            ),
            "obstacle_cloud.max_wait_s": ParameterValue(
                obstacle_cloud_max_wait_s, value_type=float
            ),
            "obstacle_cloud.max_age_s": ParameterValue(
                obstacle_cloud_max_age_s, value_type=float
            ),
        })
        return [Node(
            package="point_lio", executable="pointlio_mapping", name="point_lio",
            output="screen", parameters=parameters, remappings=remappings,
        )]

    point_lio_node = OpaqueFunction(function=point_lio_setup)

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
                "lio_body_frame": lio_body_frame,
                "expected_lio_parent_frame_id": expected_lio_parent_frame_id,
                "expected_lio_child_frame_id": expected_lio_child_frame_id,
                "z_offset": 0.20,
                "use_sim_time": use_sim_time,
                # 显式声明类型：LaunchConfiguration 求值出来是字符串，而节点侧是
                # declare_parameter<double/int/bool>，不显式给 value_type 就得赌
                # launch_ros 的类型推断，推错只会在真正启动时抛，测试里看不出来。
                "divergence_max_speed_mps": ParameterValue(
                    divergence_max_speed_mps, value_type=float
                ),
                "divergence_speed_hits": ParameterValue(divergence_speed_hits, value_type=int),
                "divergence_max_abs_z_m": ParameterValue(divergence_max_abs_z_m, value_type=float),
                "divergence_max_range_m": ParameterValue(divergence_max_range_m, value_type=float),
                "divergence_latch": ParameterValue(divergence_latch, value_type=bool),
            }
        ],
    )

    gicp_node = Node(
        package="small_gicp_relocalization",
        executable="small_gicp_relocalization_node",
        name="small_gicp_relocalization",
        output="screen",
        condition=LaunchConfigurationEquals("localization_mode", "relocalization"),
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
                # fail-closed 门控：缺 PCD / GICP 不收敛 / 位姿跳变 / 结果过期时
                # 不再广播恒等 map->odom（详见 small_gicp_relocalization fork 注释）。
                "max_correction_translation": 1.0,
                "max_correction_rotation": 0.5,
                "registration_timeout": 3.0,
                "use_sim_time": use_sim_time,
            }
        ],
    )

    lio_only_map_to_odom = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name="lio_only_map_to_odom",
        output="screen",
        condition=LaunchConfigurationEquals("localization_mode", "lio_only"),
        arguments=[
            "--frame-id",
            map_frame,
            "--child-frame-id",
            odom_frame,
        ],
        parameters=[{"use_sim_time": use_sim_time}],
        remappings=remappings,
    )

    return LaunchDescription(
        [
            declare_world,
            declare_mode,
            declare_localization_mode,
            declare_use_sim_time,
            declare_initialize_gyro_bias,
            declare_obstacle_cloud_enabled,
            declare_obstacle_cloud_max_wait_s,
            declare_obstacle_cloud_max_age_s,
            declare_point_lio_cfg,
            declare_mid360_tag_filter,
            declare_mid360_self_filter,
            declare_lidar_mount,
            declare_map_frame,
            declare_odom_frame,
            declare_base_frame,
            declare_lidar_frame,
            declare_lio_body_frame,
            declare_expected_lio_parent_frame_id,
            declare_expected_lio_child_frame_id,
            declare_big_yaw_frame,
            declare_input_cloud_topic,
            declare_input_odom_topic,
            declare_divergence_max_speed_mps,
            declare_divergence_speed_hits,
            declare_divergence_max_abs_z_m,
            declare_divergence_max_range_m,
            declare_divergence_latch,
            point_lio_node,
            pose_adapter_node,
            gicp_node,
            lio_only_map_to_odom,
        ]
    )
