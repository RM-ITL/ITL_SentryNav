# pyright: reportMissingImports=false, reportAttributeAccessIssue=false

"""Main entry point for sisyphus_nav bringup.

Composes localization, navigation, robot_state_publisher, and optional RViz
into a single launch description.  This is the file users invoke on the
sentinel robot:

    ros2 launch sisyphus_nav sisyphus_bringup.launch.py map:=/path/to/map.yaml
"""

import math
import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    LogInfo,
    OpaqueFunction,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.descriptions import ParameterFile
from launch_ros.substitutions import FindPackageShare
from nav2_common.launch import RewrittenYaml


def _is_enabled(value: str) -> bool:
    return value.lower() not in ("false", "0", "no", "off", "")


def _validate_map_yaml(map_str: str) -> None:
    """Fail fast when the YAML exists but its referenced raster does not."""
    try:
        with open(map_str, encoding="utf-8") as map_file:
            config = yaml.safe_load(map_file)
    except (OSError, yaml.YAMLError) as exc:
        raise RuntimeError(f"地图 YAML 无法读取或解析: {map_str}: {exc}") from exc

    if not isinstance(config, dict) or not isinstance(config.get("image"), str):
        raise RuntimeError(f"地图 YAML 缺少字符串 image 字段: {map_str}")
    image_name = config["image"].strip()
    if not image_name:
        raise RuntimeError(f"地图 YAML 的 image 字段为空: {map_str}")
    image_path = image_name if os.path.isabs(image_name) else os.path.join(
        os.path.dirname(map_str), image_name
    )
    if not os.path.isfile(image_path):
        raise RuntimeError(
            f"地图 YAML 引用的图像不存在: {image_path}（来自 {map_str}）。"
            " 请确认 YAML 与 PGM 使用同一 stem，或先执行 ./nav.sh deploy-map <world>。"
        )


def _resolve_rviz_config(rviz_config_raw: str) -> str:
    if rviz_config_raw:
        return rviz_config_raw
    try:
        nav2_bringup_dir = get_package_share_directory("nav2_bringup")
        return os.path.join(nav2_bringup_dir, "rviz", "nav2_default_view.rviz")
    except Exception:
        return ""


def _select_params_file(
    sisyphus_nav_dir: str,
    params_file_raw: str,
    start_terrain_obstacles_raw: str,
    start_map_server_raw: str = "false",
    use_sim_time_raw: str = "false",
) -> str:
    if params_file_raw:
        return params_file_raw
    # 请求静态地图时，仿真时钟也不能把它退化成无地图的滚动 profile。
    # 所有节点的 use_sim_time 由 launch 单独覆盖，地图策略与时钟选择相互独立。
    if _is_enabled(start_map_server_raw):
        profile = "nav2_params_terrain_static.yaml"
    elif _is_enabled(use_sim_time_raw):
        profile = "nav2_params_simulation.yaml"
    elif _is_enabled(start_terrain_obstacles_raw):
        profile = "nav2_params_terrain.yaml"
    else:
        profile = "nav2_params.yaml"
    return os.path.join(sisyphus_nav_dir, "config", profile)


def _override_robot_radius(params_file, raw_radius):
    if not raw_radius:
        return params_file
    try:
        radius = float(raw_radius)
        if not math.isfinite(radius) or radius <= 0.0:
            raise ValueError()
    except (TypeError, ValueError) as error:
        raise RuntimeError("robot_radius 必须为空或有限正数，单位为米") from error
    with open(params_file, encoding="utf-8") as stream:
        config = yaml.safe_load(stream)
    rewrites = {}
    for costmap in ("local_costmap", "global_costmap"):
        try:
            parameters = config[costmap][costmap]["ros__parameters"]
            footprint = parameters.get("footprint", "")
            if footprint not in ("", "[]", []):
                raise ValueError("存在多边形 footprint，robot_radius 不会决定实际轮廓")
            inflation = float(parameters["inflation_layer"]["inflation_radius"])
            if not math.isfinite(inflation) or inflation < 0.0:
                raise ValueError("inflation_radius 非法")
        except (KeyError, TypeError, ValueError) as error:
            raise RuntimeError(f"{costmap} 无法应用圆形包络覆盖：{error}") from error
        prefix = f"{costmap}.{costmap}.ros__parameters."
        rewrites[prefix + "robot_radius"] = str(radius)
        # 原配置的 0.25/0.45 m 相差 0.20 m；扩大包络时保留这段软代价区，不缩小更大配置。
        rewrites[prefix + "inflation_layer.inflation_radius"] = str(max(inflation, radius + 0.20))
    return RewrittenYaml(source_file=params_file, root_key="", param_rewrites=rewrites, convert_types=True)


def _override_terrain_validity(params_file, selected_params_file, mode):
    if mode == "legacy":
        return params_file
    if mode != "strict":
        raise RuntimeError("terrain_validity_mode 必须是 legacy 或 strict")
    with open(selected_params_file, encoding="utf-8") as stream:
        config = yaml.safe_load(stream)
    rewrites = {}
    for source in ("terrain_analysis", "terrain_analysis_ext"):
        parameters = config[source]["ros__parameters"]
        if parameters.get("noDecayDis", 0) != 0:
            raise RuntimeError("严格模式要求 noDecayDis=0")
        rewrites[source + ".ros__parameters.strict_validity"] = "true"
    for costmap, source, topic in (
        ("local_costmap", "terrain_analysis", "/terrain_map_status"),
        ("global_costmap", "terrain_analysis_ext", "/terrain_map_ext_status"),
    ):
        parameters = config[costmap][costmap]["ros__parameters"]
        layers = [name for name in parameters.get("plugins", []) if
                  parameters.get(name, {}).get("plugin") ==
                  "pb_nav2_costmap_2d::IntensityVoxelLayer"]
        if len(layers) != 1:
            raise RuntimeError("严格模式要求 IntensityVoxelLayer 消费适配")
        prefix = f"{costmap}.{costmap}.ros__parameters.{layers[0]}."
        rewrites[f"{costmap}.{costmap}.ros__parameters.update_frequency"] = "10.0"
        rewrites.update({prefix + "require_point_expiry": "true",
                         prefix + "terrain_source": source,
                         prefix + "terrain_status_topic": topic,
                         prefix + "consumer_name": costmap,
                         prefix + "consumer_status_topic": f"/{costmap}/terrain_consumer_status"})
    return RewrittenYaml(source_file=params_file, root_key="", param_rewrites=rewrites,
                         convert_types=True)


def _launch_setup(context, *args, **kwargs):
    use_sim_time_str = context.launch_configurations.get("use_sim_time", "false")
    use_sim_time = _is_enabled(use_sim_time_str)
    map_str = context.launch_configurations.get("map", "")
    use_rviz_str = context.launch_configurations.get("use_rviz", "false")
    rviz_config_str = context.launch_configurations.get("rviz_config", "")
    params_file_raw = context.launch_configurations.get("params_file", "")
    start_terrain_obstacles_str = context.launch_configurations.get(
        "start_terrain_obstacles", "false"
    )
    start_localization_str = context.launch_configurations.get("start_localization", "true")
    start_map_server_str = context.launch_configurations.get("start_map_server", "false")
    start_odom_bridge_str = context.launch_configurations.get("start_odom_bridge", "true")
    start_robot_state_publisher_str = context.launch_configurations.get(
        "start_robot_state_publisher", "true"
    )
    lidar_mount_str = context.launch_configurations.get("lidar_mount", "legacy")
    legacy_nav_validation_str = context.launch_configurations.get(
        "legacy_nav_validation", "false"
    )
    obstacle_cloud_mode_str = context.launch_configurations.get(
        "obstacle_cloud_mode", "legacy"
    )
    obstacle_support_mode_str = context.launch_configurations.get(
        "obstacle_support_mode", "off"
    )
    if obstacle_cloud_mode_str not in ("legacy", "shadow", "filtered"):
        raise RuntimeError("obstacle_cloud_mode 必须是 legacy、shadow 或 filtered")
    if obstacle_support_mode_str not in ("off", "representative", "spatial", "temporal"):
        raise RuntimeError("obstacle_support_mode 非法")
    if obstacle_cloud_mode_str == "filtered" and obstacle_support_mode_str == "off":
        raise RuntimeError("obstacle_cloud_mode=filtered 要求 obstacle_support_mode 非 off")

    sisyphus_nav_dir = get_package_share_directory("sisyphus_nav")
    params_file = _select_params_file(
        sisyphus_nav_dir,
        params_file_raw,
        start_terrain_obstacles_str,
        start_map_server_str,
        use_sim_time_str,
    )
    selected_params_file = params_file
    params_file = _override_robot_radius(params_file, context.launch_configurations.get("robot_radius", ""))
    validity_mode = context.launch_configurations.get("terrain_validity_mode", "legacy")
    if validity_mode == "strict" and not _is_enabled(start_terrain_obstacles_str):
        raise RuntimeError("严格模式要求 start_terrain_obstacles=true")
    params_file = _override_terrain_validity(params_file, selected_params_file, validity_mode)
    terrain_params = ParameterFile(params_file, allow_substs=True)
    terrain_overrides = {
        "obstacle_cloud_mode": obstacle_cloud_mode_str,
        "obstacle_support_mode": obstacle_support_mode_str,
        "obstacle_cloud_topic": "registered_scan_obstacles",
        "obstacle_cloud_status_topic": "obstacle_cloud_status",
        "obstacle_cloud_pair_wait_s": 0.2,
    }

    # 落到 nav2_params.yaml 意味着这一趟没有任何障碍输入：该 profile 的 obstacle_layer
    # 订阅 `scan`，而本仓导航分支不存在 /scan 发布者，costmap 恒为空。Nav2 仍会规划并
    # 输出控制量，等于无感知行驶。文件顶部有注释警告，但注释在运行时不可见——现场只会
    # 看到"节点都起来了、路径也有"，因此这里必须打一条运行时可见的告警。
    profile_warnings = []
    if os.path.basename(selected_params_file) == "nav2_params.yaml":
        profile_warnings.append(
            LogInfo(
                msg=(
                    "[sisyphus_bringup] 警告：正在使用无障碍输入的 profile "
                    f"{selected_params_file}。该 profile 的 costmap 订阅 `scan`，本仓导航分支没有 "
                    "/scan 发布者，costmap 将恒为空——Nav2 会照常规划和输出速度，但完全"
                    "不感知障碍（fail-open）。正式障碍链请设置 start_terrain_obstacles:=true。"
                )
            )
        )

    map_server_actions = []
    if _is_enabled(start_map_server_str):
        if not map_str:
            raise RuntimeError("start_map_server=true 时必须提供非空 map:=<yaml 路径>")
        # 缺图必须 fail-fast。map_server 拿不到 yaml 时不会退出，而是停在 unconfigured，
        # lifecycle_manager 随之卡住并拖住整个 Nav2 bringup，现场只能看到"节点起了但
        # 一直不 active"。这里直接报错，把 world 名写错/地图没部署的情况立刻暴露。
        if not os.path.isfile(map_str):
            raise RuntimeError(
                f"start_map_server=true 但地图文件不存在: {map_str}。"
                " 请确认 world:= 与 sentry_localization/maps/<mode>/ 下的实际 stem 一致，"
                " 或先执行 ./nav.sh deploy-map <world> 部署地图。"
            )
        _validate_map_yaml(map_str)
        map_server_actions = [
            Node(
                package="nav2_map_server",
                executable="map_server",
                name="map_server",
                output="screen",
                parameters=[{"yaml_filename": map_str, "use_sim_time": use_sim_time}],
            ),
            Node(
                package="nav2_lifecycle_manager",
                executable="lifecycle_manager",
                name="lifecycle_manager_map_server",
                output="screen",
                parameters=[{
                    "autostart": True,
                    "node_names": ["map_server"],
                    "use_sim_time": use_sim_time,
                }],
            ),
        ]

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
            "legacy_nav_validation": legacy_nav_validation_str,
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
            "legacy_nav_validation": legacy_nav_validation_str,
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

    # ── Optional terrain obstacle chain ────────────────────────────
    loam_interface_node = Node(
        package="loam_interface",
        executable="loam_interface_node",
        name="loam_interface",
        output="screen",
        parameters=[terrain_params, {"use_sim_time": LaunchConfiguration("use_sim_time"),
                                    "registered_obstacle_topic": "cloud_registered_obstacles",
                                    "registered_obstacle_output_topic": "registered_scan_obstacles"}],
    )

    terrain_analysis_node = Node(
        package="terrain_analysis",
        executable="terrainAnalysis",
        name="terrain_analysis",
        output="screen",
        parameters=[terrain_params, {"use_sim_time": LaunchConfiguration("use_sim_time"),
                                    **terrain_overrides}],
    )

    terrain_analysis_ext_node = Node(
        package="terrain_analysis_ext",
        executable="terrainAnalysisExt",
        name="terrain_analysis_ext",
        output="screen",
        parameters=[terrain_params, {"use_sim_time": LaunchConfiguration("use_sim_time"),
                                    **terrain_overrides}],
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
            "lidar_mount": lidar_mount_str,
        }.items(),
    )

    # ── RViz (optional) ──────────────────────────────────────────
    actions = []
    # 告警放最前，确保在 Nav2/Point-LIO 的启动日志之前出现。
    actions.extend(profile_warnings)
    actions.extend(map_server_actions)
    if _is_enabled(start_localization_str):
        actions.append(localization)
    if _is_enabled(start_terrain_obstacles_str):
        actions.extend([loam_interface_node, terrain_analysis_node, terrain_analysis_ext_node])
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
                        "empty (falls back to the nav2_bringup default view).",
        ),
        DeclareLaunchArgument(
            "params_file",
            default_value="",
            description="Full path to Nav2/terrain parameters. Empty selects nav2_params.yaml, or nav2_params_terrain.yaml when start_terrain_obstacles is true.",
        ),
        DeclareLaunchArgument(
            "start_terrain_obstacles",
            default_value="false",
            description="Start loam_interface + terrain_analysis + terrain_analysis_ext and use the terrain Nav2 profile when params_file is empty.",
        ),
        DeclareLaunchArgument("terrain_validity_mode", default_value="legacy"),
        DeclareLaunchArgument(
            "obstacle_cloud_mode", default_value="legacy",
            choices=["legacy", "shadow", "filtered"],
            description="Independent obstacle cloud input mode; legacy is the default.",
        ),
        DeclareLaunchArgument(
            "obstacle_support_mode", default_value="off",
            choices=["off", "representative", "spatial", "temporal"],
            description="C1/C2/C3 support policy; off is the default.",
        ),
        DeclareLaunchArgument(
            "start_localization",
            default_value="true",
            description="Start sisyphus_nav AMCL/map_server localization. Set false when an external localization owner publishes map->odom.",
        ),
        DeclareLaunchArgument(
            "start_map_server",
            default_value="false",
            description="Start only Nav2 map_server without AMCL; used by Point-LIO lio_only navigation.",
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
        DeclareLaunchArgument(
            "lidar_mount",
            default_value="legacy",
            choices=["legacy", "inverted_520"],
            description=(
                "Mid360 安装 preset，透传给 sentry_description RSP（legacy/inverted_520）。"
                "inverted_520 的高度已有 SW/带载尺量依据，方向、水平偏置与随动关系"
                "仍待现场确认。"
            ),
        ),
        DeclareLaunchArgument(
            "legacy_nav_validation",
            default_value="false",
            description="启用临时低速、仅检查 XY 的 Nav2 控制器配置。",
        ),
        DeclareLaunchArgument(
            "robot_radius", default_value="",
            description="整车旋转包络加余量后的圆半径（米）；非空时同时覆盖两个 costmap 并保留膨胀宽度。",
        ),
        OpaqueFunction(function=_launch_setup),
    ])
