# pyright: reportMissingImports=false, reportAttributeAccessIssue=false

"""Main entry point for sisyphus_nav bringup.

Composes localization, navigation, robot_state_publisher, and optional RViz
into a single launch description.  This is the file users invoke on the
sentinel robot:

    ros2 launch sisyphus_nav sisyphus_bringup.launch.py map:=/path/to/map.yaml
"""

import os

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


def _is_enabled(value: str) -> bool:
    return value.lower() not in ("false", "0", "no", "off", "")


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
    # 仿真优先于其它分支：仿真 profile 由 terrain profile 派生（同一套障碍链与高度门），
    # 只额外把 use_sim_time 打开。若不在这里分流，仿真会拿到 use_sim_time: false 的
    # 实车 profile，所有节点用墙钟而 /clock 是仿真时钟，TF 立刻全部超出容差。
    if _is_enabled(use_sim_time_raw):
        profile = "nav2_params_simulation.yaml"
    elif _is_enabled(start_map_server_raw):
        profile = "nav2_params_terrain_static.yaml"
    elif _is_enabled(start_terrain_obstacles_raw):
        profile = "nav2_params_terrain.yaml"
    else:
        profile = "nav2_params.yaml"
    return os.path.join(sisyphus_nav_dir, "config", profile)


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
    legacy_nav_validation_str = context.launch_configurations.get(
        "legacy_nav_validation", "false"
    )

    sisyphus_nav_dir = get_package_share_directory("sisyphus_nav")
    params_file = _select_params_file(
        sisyphus_nav_dir,
        params_file_raw,
        start_terrain_obstacles_str,
        start_map_server_str,
        use_sim_time_str,
    )
    terrain_params = ParameterFile(params_file, allow_substs=True)

    # 落到 nav2_params.yaml 意味着这一趟没有任何障碍输入：该 profile 的 obstacle_layer
    # 订阅 `scan`，而本仓导航分支不存在 /scan 发布者，costmap 恒为空。Nav2 仍会规划并
    # 输出控制量，等于无感知行驶。文件顶部有注释警告，但注释在运行时不可见——现场只会
    # 看到"节点都起来了、路径也有"，因此这里必须打一条运行时可见的告警。
    profile_warnings = []
    if os.path.basename(params_file) == "nav2_params.yaml":
        profile_warnings.append(
            LogInfo(
                msg=(
                    "[sisyphus_bringup] 警告：正在使用无障碍输入的 profile "
                    f"{params_file}。该 profile 的 costmap 订阅 `scan`，本仓导航分支没有 "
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
        parameters=[terrain_params, {"use_sim_time": LaunchConfiguration("use_sim_time")}],
    )

    terrain_analysis_node = Node(
        package="terrain_analysis",
        executable="terrainAnalysis",
        name="terrain_analysis",
        output="screen",
        parameters=[terrain_params, {"use_sim_time": LaunchConfiguration("use_sim_time")}],
    )

    terrain_analysis_ext_node = Node(
        package="terrain_analysis_ext",
        executable="terrainAnalysisExt",
        name="terrain_analysis_ext",
        output="screen",
        parameters=[terrain_params, {"use_sim_time": LaunchConfiguration("use_sim_time")}],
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
                        "empty (tries sentry_nav2 then nav2_bringup default).",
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
            "legacy_nav_validation",
            default_value="false",
            description="启用临时低速、仅检查 XY 的 Nav2 控制器配置。",
        ),
        OpaqueFunction(function=_launch_setup),
    ])
