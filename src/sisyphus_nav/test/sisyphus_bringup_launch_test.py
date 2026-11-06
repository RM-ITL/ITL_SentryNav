import importlib.util
import math
import re
import xml.etree.ElementTree as ET
from pathlib import Path

import yaml
import pytest
from launch import LaunchContext
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch_ros.actions import Node


def _load_sisyphus_bringup_module():
    launch_file = Path(__file__).parents[1] / "launch" / "sisyphus_bringup.launch.py"
    spec = importlib.util.spec_from_file_location("sisyphus_bringup_launch", launch_file)
    module = importlib.util.module_from_spec(spec)
    assert spec.loader is not None
    spec.loader.exec_module(module)
    return module


def _load_navigation_module():
    launch_file = Path(__file__).parents[1] / "launch" / "navigation.launch.py"
    spec = importlib.util.spec_from_file_location("sisyphus_navigation_launch", launch_file)
    module = importlib.util.module_from_spec(spec)
    assert spec.loader is not None
    spec.loader.exec_module(module)
    return module


def _load_local_rviz_module():
    launch_file = Path(__file__).parents[1] / "launch" / "local_rviz.launch.py"
    spec = importlib.util.spec_from_file_location("sisyphus_local_rviz_launch", launch_file)
    module = importlib.util.module_from_spec(spec)
    assert spec.loader is not None
    spec.loader.exec_module(module)
    return module


def _declare_launch_argument_names(launch_description):
    names = set()
    for entity in launch_description.entities:
        if isinstance(entity, DeclareLaunchArgument):
            names.add(getattr(entity, "name", getattr(entity, "_name", None)))
    return names


def _iter_rviz_displays(displays):
    for display in displays:
        yield display
        yield from _iter_rviz_displays(display.get("Displays", []))


def test_local_rviz_is_an_independent_boolean_controlled_entry():
    module = _load_local_rviz_module()
    description = module.generate_launch_description()
    names = _declare_launch_argument_names(description)

    assert {
        "use_local_rviz",
        "rviz_config",
        "use_sim_time",
        "ros_domain_id",
        "rmw_implementation",
    }.issubset(names)

    rviz_nodes = [
        entity
        for entity in description.entities
        if isinstance(entity, Node) and str(entity.node_executable) == "rviz2"
    ]
    assert len(rviz_nodes) == 1

    source = (Path(__file__).parents[1] / "launch" / "local_rviz.launch.py").read_text(
        encoding="utf-8"
    )
    assert "condition=IfCondition(use_local_rviz)" in source
    assert '"ROS_LOCALHOST_ONLY": "0"' in source
    assert "sentry_bringup" not in source
    assert "competition.launch.py" not in source


def test_remote_rviz_profile_shows_navigation_and_keeps_pointclouds_off():
    config_file = Path(__file__).parents[3] / 'config/profiles/visualization/remote_navigation.rviz'
    config = yaml.safe_load(config_file.read_text(encoding="utf-8"))
    manager = config["Visualization Manager"]
    displays = list(_iter_rviz_displays(manager["Displays"]))
    by_name = {display.get("Name"): display for display in displays}

    assert manager["Global Options"]["Fixed Frame"] == "map"
    assert by_name["运行地图"]["Topic"]["Value"] == "/map"
    assert by_name["运行地图"]["Topic"]["Durability Policy"] == "Transient Local"
    assert by_name["机器人模型"]["Description Topic"]["Value"] == "/robot_description"
    assert by_name["里程计轨迹"]["Topic"]["Value"] == "/odom"
    assert by_name["里程计轨迹"]["Topic"]["Reliability Policy"] == "Best Effort"
    assert by_name["全局代价地图"]["Topic"]["Value"] == "/global_costmap/costmap"
    assert by_name["局部代价地图"]["Topic"]["Value"] == "/local_costmap/costmap"
    assert by_name["全局路径"]["Topic"]["Value"] == "/plan"
    assert by_name["底盘轮廓"]["Topic"]["Value"] == "/local_costmap/published_footprint"
    assert by_name["TF"]["Enabled"] is True

    heavy_displays = [
        display
        for display in displays
        if display.get("Class") == "rviz_default_plugins/PointCloud2"
    ]
    assert {display["Topic"]["Value"] for display in heavy_displays} == {
        "/terrain_map_ext",
        "/terrain_map",
        "/registered_scan",
        "/livox/lidar/pointcloud",
    }
    assert all(display["Enabled"] is False for display in heavy_displays)
    assert all(display["Value"] is False for display in heavy_displays)

    assert any(
        panel["Class"] == "nav2_rviz_plugins/Navigation 2"
        for panel in config["Panels"]
    )
    assert any(
        tool["Class"] == "nav2_rviz_plugins/GoalTool" for tool in manager["Tools"]
    )


def test_mid360_raw_rviz_profile_uses_driver_topic_and_sensor_frame():
    config_file = Path(__file__).parents[3] / 'config/profiles/visualization/mid360_raw.rviz'
    config = yaml.safe_load(config_file.read_text(encoding="utf-8"))
    manager = config["Visualization Manager"]
    displays = list(_iter_rviz_displays(manager["Displays"]))
    clouds = [
        display
        for display in displays
        if display.get("Class") == "rviz_default_plugins/PointCloud2"
    ]

    assert manager["Global Options"]["Fixed Frame"] == "mid360_frame"
    assert len(clouds) == 1
    assert clouds[0]["Topic"]["Value"] == "/livox/lidar/pointcloud"
    assert clouds[0]["Topic"]["Reliability Policy"] == "Best Effort"
    assert clouds[0]["Enabled"] is True
    assert clouds[0]["Value"] is True
    assert not any(
        panel["Class"] == "nav2_rviz_plugins/Navigation 2"
        for panel in config["Panels"]
    )


def test_nav_workflow_exposes_local_rviz_without_remote_process_ownership():
    script = Path(__file__).parents[3] / "nav.sh"
    text = script.read_text(encoding="utf-8") + "\n".join(
        path.read_text(encoding="utf-8") for path in sorted((script.parent/"scripts/nav").glob("*.sh")))

    assert "cmd_local_rviz" in text
    options = (script.parent/'scripts/nav_options.sh').read_text()
    assert 'local-rviz|rviz) cmd_local_rviz "${NAV_ARGS[0]:-true}" navigation false' in options
    assert 'raw-rviz) cmd_local_rviz "${NAV_ARGS[0]:-true}" raw false' in options
    assert "mid360_raw.rviz" in text
    assert "use_local_rviz:=\"${enabled}\"" in text
    assert "ROS_LOCALHOST_ONLY=0" in text
    assert "SENTRY_ROS_DOMAIN_ID" in text
    assert "competition.launch.py 请保持 use_rviz:=false" in text


def test_declares_v1_owner_disable_switches():
    module = _load_sisyphus_bringup_module()

    names = _declare_launch_argument_names(module.generate_launch_description())

    assert "start_localization" in names
    assert "start_map_server" in names
    assert "start_odom_bridge" in names
    assert "start_robot_state_publisher" in names
    assert "lidar_mount" in names


def test_lidar_mount_reaches_the_rsp_include_not_just_show_args():
    module = _load_sisyphus_bringup_module()
    context = LaunchContext()
    context.launch_configurations.update(
        {
            "lidar_mount": "inverted_520",
            "start_robot_state_publisher": "true",
            "start_localization": "false",
            "start_terrain_obstacles": "false",
            "start_odom_bridge": "false",
            "start_map_server": "false",
            "use_sim_time": "true",
        }
    )
    actions = module._launch_setup(context)
    rsp_includes = []
    for action in actions:
        if not isinstance(action, IncludeLaunchDescription):
            continue
        arguments = {str(key): value for key, value in action.launch_arguments}
        if "lidar_mount" in arguments:
            rsp_includes.append(arguments)

    assert len(rsp_includes) == 1
    assert rsp_includes[0]["lidar_mount"] == "inverted_520"


def test_declares_opt_in_terrain_obstacle_switches():
    module = _load_sisyphus_bringup_module()

    names = _declare_launch_argument_names(module.generate_launch_description())

    assert "start_terrain_obstacles" in names
    assert "params_file" in names


def test_declares_legacy_nav_validation_switch():
    module = _load_sisyphus_bringup_module()

    names = _declare_launch_argument_names(module.generate_launch_description())

    assert "legacy_nav_validation" in names


def test_legacy_nav_validation_switch_reaches_navigation_launch():
    source = (
        Path(__file__).parents[1] / "launch" / "sisyphus_bringup.launch.py"
    ).read_text(encoding="utf-8")
    navigation_block = source.split(
        "# ── Navigation", maxsplit=1
    )[1].split("# ── Odom bridge", maxsplit=1)[0]

    assert '"legacy_nav_validation": legacy_nav_validation_str' in navigation_block


def test_flag_parser_treats_false_variants_as_disabled():
    module = _load_sisyphus_bringup_module()

    assert module._is_enabled("false") is False
    assert module._is_enabled("0") is False
    assert module._is_enabled("no") is False
    assert module._is_enabled("true") is True
    assert module._is_enabled("1") is True


def test_params_file_selection_keeps_default_profile_reversible():
    module = _load_sisyphus_bringup_module()
    share_dir = "/tmp/sisyphus_nav"

    assert module._select_params_file(share_dir, "", "false").endswith("/config/nav2_params.yaml")
    assert module._select_params_file(share_dir, "", "true").endswith(
        "/config/nav2_params_terrain.yaml"
    )
    assert module._select_params_file(share_dir, "/tmp/custom.yaml", "true") == "/tmp/custom.yaml"
    assert module._select_params_file(share_dir, "", "true", "true").endswith(
        "/config/nav2_params_terrain_static.yaml"
    )


def test_measured_radius_reaches_both_costmaps_without_rewriting_source():
    module = _load_sisyphus_bringup_module()
    context = LaunchContext()
    context.launch_configurations.update(robot_radius="0.42", start_localization="false",
        start_map_server="false", start_terrain_obstacles="true", start_robot_state_publisher="false")
    actions = module._launch_setup(context)
    navigation = next(action for action in actions if isinstance(action, IncludeLaunchDescription)
        and any(str(name) == "legacy_nav_validation" for name, value in action.launch_arguments))
    arguments = {str(name): value for name, value in navigation.launch_arguments}
    generated = Path(arguments['params_file'].perform(context))
    try:
        data = yaml.safe_load(generated.read_text())
        for name in ('local_costmap', 'global_costmap'):
            params = data[name][name]['ros__parameters']
            assert params['robot_radius'] == pytest.approx(.42)
            assert params['inflation_layer']['inflation_radius'] >= .62-1e-9
            assert params['robot_base_frame'] == 'fake_yaw_base'
        source = Path(__file__).parents[1]/'config/nav2_params_terrain.yaml'
        assert yaml.safe_load(source.read_text())['local_costmap']['local_costmap']['ros__parameters']['robot_radius'] == .25
    finally:
        generated.unlink()


@pytest.mark.parametrize('radius', ['0', '-1', 'nan', 'inf', '错误半径'])
def test_invalid_radius_override_is_rejected(radius):
    with pytest.raises(RuntimeError, match='robot_radius'):
        _load_sisyphus_bringup_module()._override_robot_radius('/not_used.yaml', radius)


def test_radius_override_rejects_a_competing_polygon(tmp_path):
    source = Path(__file__).parents[1]/'config/nav2_params_terrain.yaml'
    config = yaml.safe_load(source.read_text())
    config['local_costmap']['local_costmap']['ros__parameters']['footprint'] = '[[0,0],[1,0],[0,1]]'
    path = tmp_path/'polygon.yaml'
    path.write_text(yaml.safe_dump(config))
    with pytest.raises(RuntimeError, match='footprint'):
        _load_sisyphus_bringup_module()._override_robot_radius(str(path), '.42')


def test_obstacle_free_profile_emits_a_runtime_warning():
    # nav2_params.yaml 的 obstacle_layer 订阅 `scan`，而导航分支没有 /scan 发布者，
    # costmap 恒为空、Nav2 fail-open。文件顶部的注释在运行时不可见，现场只会看到
    # "节点起了、路径也有"，所以落到该 profile 时必须有一条运行时可见的告警。
    source = (Path(__file__).parents[1] / "launch" / "sisyphus_bringup.launch.py").read_text(
        encoding="utf-8"
    )
    assert "LogInfo" in source
    assert "profile_warnings" in source
    assert "nav2_params.yaml" in source
    # 告警必须先于其它 action 加入，否则会被 Nav2/Point-LIO 的启动日志淹没。
    assert source.index("actions.extend(profile_warnings)") < source.index(
        "actions.extend(map_server_actions)"
    )


def test_navigation_does_not_launch_dead_velocity_smoother():
    module = _load_navigation_module()
    entities = module.generate_launch_description().entities

    executables = [
        str(entity.node_executable)
        for entity in entities
        if isinstance(entity, Node)
    ]

    assert "velocity_smoother" not in module.LIFECYCLE_NODES
    assert "velocity_smoother" not in executables


def test_navigation_controller_has_default_and_validation_branches():
    module = _load_navigation_module()
    entities = module.generate_launch_description().entities

    controller_nodes = [
        entity
        for entity in entities
        if isinstance(entity, Node)
        and str(entity.node_executable) == "controller_server"
    ]

    assert len(controller_nodes) == 2
    source = (Path(__file__).parents[1] / "launch" / "navigation.launch.py").read_text(
        encoding="utf-8"
    )
    assert "UnlessCondition(legacy_nav_validation)" in source
    assert "IfCondition(legacy_nav_validation)" in source
    assert "nav2_legacy_validation_overrides.yaml" in source


def test_legacy_validation_profile_is_xy_only_and_low_speed():
    params_file = (
        Path(__file__).parents[1]
        / "config"
        / "nav2_legacy_validation_overrides.yaml"
    )
    params = yaml.safe_load(params_file.read_text(encoding="utf-8"))[
        "controller_server"
    ]["ros__parameters"]

    assert params["goal_checker_plugins"] == ["xy_only_goal_checker"]
    assert (
        params["xy_only_goal_checker"]["plugin"]
        == "nav2_controller::SimpleGoalChecker"
    )
    assert params["xy_only_goal_checker"]["yaw_goal_tolerance"] > math.pi
    assert params["xy_only_goal_checker"]["xy_goal_tolerance"] == 0.10

    controller = params["FollowPath"]
    assert controller["vx_min"] == -0.35
    assert controller["vx_max"] == 0.35
    # Humble MPPI 按 ±vy_max、±wz_max 对称限幅；vy_min/wz_min 不被读取，不应出现。
    assert controller["vy_max"] == 0.35
    assert controller["wz_max"] == 0.0
    assert "vy_min" not in controller
    assert "wz_min" not in controller


def test_map_server_use_sim_time_is_converted_to_bool():
    module = _load_sisyphus_bringup_module()

    assert module._is_enabled("false") is False
    source = (
        Path(__file__).parents[1] / "launch" / "sisyphus_bringup.launch.py"
    ).read_text(encoding="utf-8")
    assert "use_sim_time = _is_enabled(use_sim_time_str)" in source
    assert '"use_sim_time": use_sim_time,' in source


def test_recovery_tree_removes_spin_but_keeps_translation_recovery():
    tree_file = Path(__file__).parents[3] / 'config/planning/behavior_trees/navigate_w_recovery.xml'
    root = ET.parse(tree_file).getroot()
    tags = {element.tag for element in root.iter()}

    assert "Spin" not in tags
    assert "BackUp" in tags
    assert "Wait" in tags


def test_behavior_plugins_do_not_advertise_unused_spin_plugin():
    params_file = Path(__file__).parents[1] / "config" / "nav2_params.yaml"
    text = params_file.read_text(encoding="utf-8")

    plugins_line = re.search(r"behavior_plugins:\s*\[(.*?)\]", text)
    assert plugins_line is not None
    plugins = {item.strip() for item in plugins_line.group(1).split(",")}

    assert "spin" not in plugins
    assert {"backup", "drive_on_heading", "wait"}.issubset(plugins)
    assert "nav2_behaviors/Spin" not in text


def test_through_poses_uses_its_own_multi_goal_tree():
    # 此前三个 profile 的 default_nav_through_poses_bt_xml 都错指单目标树
    # navigate_w_recovery.xml（自标注 S2.5 占位）：那棵树用 ComputePathToPose 读
    # {goal}，而 NavigateThroughPoses action 填的是 {goals} 数组，二者不匹配。
    # 现在指向独立的 through_poses 树，且该树必须真的用 {goals} + RemovePassedGoals。
    for profile in ALL_NAV2_PROFILES:
        text = (Path(__file__).parents[1] / "config" / profile).read_text(encoding="utf-8")
        through = re.search(r"default_nav_through_poses_bt_xml:\s*(.+)", text)
        to_pose = re.search(r"default_nav_to_pose_bt_xml:\s*(.+)", text)
        assert through is not None and to_pose is not None, profile
        through_xml = through.group(1).strip()
        to_pose_xml = to_pose.group(1).strip()
        assert through_xml != to_pose_xml, profile
        assert through_xml.endswith("navigate_through_poses_w_recovery.xml"), profile

    tree_file = (
        Path(__file__).parents[3] / 'config/planning/behavior_trees/navigate_through_poses_w_recovery.xml'
    )
    root = ET.fromstring(tree_file.read_text(encoding="utf-8"))
    tags = {node.tag for node in root.iter()}
    assert "ComputePathThroughPoses" in tags
    assert "RemovePassedGoals" in tags
    assert "ComputePathToPose" not in tags
    # V1 下 cmd_vel_adapter 丢弃 Nav2 的 angular.z 且 MPPI wz=0，Spin 结构性无效。
    assert "Spin" not in tags


# ── S2.F.1 dry-run 前置 CV 修复回归测试 ───────────────────────────


def _read_nav2_params_text():
    params_file = Path(__file__).parents[1] / "config" / "nav2_params.yaml"
    return params_file.read_text(encoding="utf-8")


def _read_terrain_params_text():
    params_file = Path(__file__).parents[1] / "config" / "nav2_params_terrain.yaml"
    return params_file.read_text(encoding="utf-8")


def _read_static_terrain_params_text():
    params_file = Path(__file__).parents[1] / "config" / "nav2_params_terrain_static.yaml"
    return params_file.read_text(encoding="utf-8")


def _assert_yaml_has_no_duplicate_keys(text):
    class UniqueKeyLoader(yaml.SafeLoader):
        pass

    def construct_mapping(loader, node, deep=False):
        mapping = {}
        seen = set()
        for key_node, value_node in node.value:
            key = loader.construct_object(key_node, deep=deep)
            assert key not in seen, (
                f"Duplicate YAML key {key!r} at line {key_node.start_mark.line + 1}"
            )
            seen.add(key)
            mapping[key] = loader.construct_object(value_node, deep=deep)
        return mapping

    UniqueKeyLoader.add_constructor(
        yaml.resolver.BaseResolver.DEFAULT_MAPPING_TAG, construct_mapping
    )
    yaml.load(text, Loader=UniqueKeyLoader)


def _parse_mppi_critics(text):
    critics_line = re.search(r"critics:\s*\[(.*?)\]", text)
    assert critics_line is not None, "FollowPath.critics list not found"
    return {item.strip() for item in critics_line.group(1).split(",")}


def test_mppi_uses_omni_motion_model_not_diffdrive():
    # CV-1: 锁 yaw 全向底盘必须用 Omni；DiffDrive 会强制 vy≡0，车到不了任意 2D 目标。
    text = _read_nav2_params_text()

    motion_model = re.search(r"motion_model:\s*\"?(\w+)\"?", text)
    assert motion_model is not None
    assert motion_model.group(1) == "Omni"
    assert "DiffDrive" not in text


def test_mppi_plugin_uses_fully_qualified_class_name():
    # CV-9（NUC dry-run 2026-06-19 暴露）：humble 版 nav2 注册名是
    # nav2_mppi_controller::MPPIController；写成 mppi::MPPIController 会让
    # controller_server configure FATAL（pluginlib 找不到类），拖垮整个 lifecycle。
    text = _read_nav2_params_text()

    assert "nav2_mppi_controller::MPPIController" in text
    assert "mppi::MPPIController" not in text


def test_obstacles_critic_collision_cost_is_double_literal():
    # CV-10（NUC dry-run 2026-06-19 暴露）：nav2 ObstaclesCritic.collision_cost 声明为 double，
    # YAML 裸整数 100000 会被解析成 integer → configure 抛 "invalid type" → lifecycle FATAL。
    # 必须写成带小数点的 100000.0。
    text = _read_nav2_params_text()

    collision_cost = re.search(r"collision_cost:\s*([0-9.]+)", text)
    assert collision_cost is not None
    assert "." in collision_cost.group(1), "collision_cost 必须是 double 字面量（带小数点）"


def test_bt_navigator_does_not_reference_nonexistent_pb_bt_node():
    # CV-11（NUC dry-run 2026-06-19 暴露）：pb_nav2_plugins 不提供 BT node 库，
    # plugin_lib_names 列 pb_nav2_behaviors_backup_freespace_bt_node 会致 bt_navigator
    # 加载 .so 失败 → FATAL。BackUpFreeSpace 是 behavior 插件，BT 侧用标准
    # nav2_back_up_action_bt_node 调用即可。
    text = _read_nav2_params_text()

    assert "pb_nav2_behaviors_backup_freespace_bt_node" not in text
    assert "nav2_back_up_action_bt_node" in text


def test_mppi_critics_drop_diffdrive_oriented_critics():
    # CV-1: GoalAngle/PreferForward 是 diff-drive 朝向取向，锁 yaw 全向底盘不应被对准朝向偏置；
    # critic 插件名应为 ObstaclesCritic（带 s），裸 ObstacleCritic 是错名。
    critics = _parse_mppi_critics(_read_nav2_params_text())

    assert "GoalAngleCritic" not in critics
    assert "PreferForwardCritic" not in critics
    assert "ObstacleCritic" not in critics
    assert "ObstaclesCritic" in critics


def test_package_declares_mppi_and_smac_deps():
    # CV-5: 选择性 nav2 安装下，缺这两个依赖会让 controller/planner_server 插件加载失败。
    package_file = Path(__file__).parents[1] / "package.xml"
    text = package_file.read_text(encoding="utf-8")

    assert "nav2_mppi_controller" in text
    assert "nav2_smac_planner" in text


def test_navigation_expands_bt_xml_path_substitution():
    # CV-2: nav2_params.yaml 内 default_*_bt_xml 用 $(find-pkg-share)，
    # 必须以 ParameterFile(allow_substs=True) 加载，否则 bt_navigator 拿到字面路径开文件失败。
    launch_file = Path(__file__).parents[1] / "launch" / "navigation.launch.py"
    text = launch_file.read_text(encoding="utf-8")

    assert "ParameterFile" in text
    assert "allow_substs" in text


def _extract_top_level_block(text, name):
    # 截取顶层块到下一个顶层键，避免断言误命中别的 costmap/profile。
    start = 0 if text.startswith(f"{name}:") else text.find(f"\n{name}:")
    assert start != -1, f"{name} block not found"
    tail = text[start:] if start == 0 else text[start + 1 :]
    next_top = re.search(r"\n[a-z_]+:\n", tail)
    return tail[: next_top.start()] if next_top else tail


def _extract_global_costmap_block(text):
    # 截取 `global_costmap:` 到下一个顶层键（behavior_server 等）之间的文本，
    # 避免断言误命中 local_costmap 段（后者本就是 rolling）。
    return _extract_top_level_block(text, "global_costmap")


def test_global_costmap_is_pure_rolling_without_static_layer():
    # CV-4（NUC dry-run 2026-06-19 实证为 B 级硬阻断）：competition 下 start_localization=false
    # → 无 map_server → static_layer 永远 "no map received" → global costmap 不 current
    # → SmacPlanner2D 无栅格 → compute_path_to_pose 失败 → bt halt，controller 从不出 cmd_vel。
    # V1 靠 GICP 提供 map→odom、不用 2D 栅格先验，故 global costmap 应走纯 rolling。
    block = _extract_global_costmap_block(_read_nav2_params_text())

    plugins_line = re.search(r"plugins:\s*\[(.*?)\]", block)
    assert plugins_line is not None, "global_costmap plugins list not found"
    plugins = {item.strip() for item in plugins_line.group(1).split(",")}

    assert "static_layer" not in plugins, "纯 rolling global 不应含 static_layer（无 /map 会阻塞）"


def test_global_costmap_defines_rolling_window_and_size():
    # CV-4：删 static_layer 不是删一行——static_layer 原本负责给 global costmap 定尺寸/原点。
    # 删掉后必须补 rolling_window:true + width/height，否则 costmap 尺寸未定义仍不能工作。
    block = _extract_global_costmap_block(_read_nav2_params_text())

    rolling = re.search(r"rolling_window:\s*(\w+)", block)
    assert rolling is not None and rolling.group(1) == "true", \
        "global_costmap 需显式 rolling_window: true"

    width = re.search(r"width:\s*(\d+)", block)
    height = re.search(r"height:\s*(\d+)", block)
    assert width is not None and height is not None, "rolling global 需显式 width/height"
    # rolling 窗口外不可规划，窗口须够大覆盖场地；20×20（半径 10m）适配 corridor 室内小场地。
    assert int(width.group(1)) >= 20, "rolling 窗口应 ≥ 20m 以覆盖测试场地"
    assert int(height.group(1)) >= 20, "rolling 窗口应 ≥ 20m 以覆盖测试场地"


def test_terrain_profile_uses_intensity_voxel_layers_not_scan_obstacle_layer():
    # CV-3 正式障碍链：terrain profile 不再订不存在的 /scan，而是复用 pb2025 的
    # terrain_map / terrain_map_ext + IntensityVoxelLayer 路线。
    text = _read_terrain_params_text()
    local_block = _extract_top_level_block(text, "local_costmap")
    global_block = _extract_top_level_block(text, "global_costmap")

    for block, source, topic in (
        (local_block, "terrain_map", "/terrain_map"),
        (global_block, "terrain_map_ext", "/terrain_map_ext"),
    ):
        plugins_line = re.search(r"plugins:\s*\[(.*?)\]", block)
        assert plugins_line is not None, "terrain costmap plugins list not found"
        plugins = {item.strip().strip('"') for item in plugins_line.group(1).split(",")}

        assert "intensity_voxel_layer" in plugins
        assert "obstacle_layer" not in plugins
        assert "static_layer" not in plugins
        assert "pb_nav2_costmap_2d::IntensityVoxelLayer" in block
        assert "observation_sources: scan" not in block
        assert f"observation_sources: {source}" in block
        assert f"topic: {topic}" in block
        assert "data_type: PointCloud2" in block


def test_terrain_profile_has_no_duplicate_yaml_keys():
    _assert_yaml_has_no_duplicate_keys(_read_terrain_params_text())


def test_static_terrain_profile_combines_prior_map_and_live_obstacles():
    text = _read_static_terrain_params_text()
    block = _extract_global_costmap_block(text)
    plugins_line = re.search(r"plugins:\s*\[(.*?)\]", block)
    assert plugins_line is not None
    plugins = {item.strip() for item in plugins_line.group(1).split(",")}

    assert {"static_layer", "intensity_voxel_layer", "inflation_layer"}.issubset(plugins)
    assert "nav2_costmap_2d::StaticLayer" in block
    assert "pb_nav2_costmap_2d::IntensityVoxelLayer" in block
    assert "rolling_window: false" in block
    config = yaml.safe_load(text)
    for name in ('local_costmap', 'global_costmap'):
        params = config[name][name]['ros__parameters']
        assert params['plugins'] == ['static_layer', 'intensity_voxel_layer', 'inflation_layer']
        assert params['track_unknown_space'] is True
        assert params['use_maximum'] is False
        assert params['static_layer']['map_topic'] == '/map'
        assert params['static_layer']['enabled'] is True
        assert params['static_layer']['footprint_clearing_enabled'] is False
        assert params['intensity_voxel_layer']['footprint_clearing_enabled'] is False
        assert params['intensity_voxel_layer']['combination_method'] == 1
        assert params['inflation_layer']['inflate_around_unknown'] is True
    _assert_yaml_has_no_duplicate_keys(text)


def test_terrain_profile_sets_voxel_layer_tf_filter_tolerance():
    # pb2025 reality profile 把 IntensityVoxelLayer 的 MessageFilter tolerance 收紧到 0.1s，
    # 避免 terrain_map(_ext) 点云在动态 TF 链上持续等待未来 TF、表现为 costmap 不收点。
    text = _read_terrain_params_text()
    local_block = _extract_top_level_block(text, "local_costmap")
    global_block = _extract_top_level_block(text, "global_costmap")

    for block in (local_block, global_block):
        assert "pb_nav2_costmap_2d::IntensityVoxelLayer" in block
        tolerance = re.search(r"tf_filter_tolerance:\s*([0-9.]+)", block)
        assert tolerance is not None
        assert float(tolerance.group(1)) == 0.1


def test_pb_intensity_voxel_plugin_library_name_is_unique():
    # 上游 pb_nav2_plugins 原先把 costmap 插件库命名为 liblayers.so，会在 LD_LIBRARY_PATH 中
    # 和 Nav2 自身 liblayers.so 混淆，NUC 运行时表现为 MPPI/Costmap plugin dlopen undefined symbol。
    plugin_xml = Path(__file__).parents[2] / "pb_nav2_plugins" / "costmap_plugins.xml"
    text = plugin_xml.read_text(encoding="utf-8")

    assert '<library path="layers">' not in text
    assert '<library path="pb_nav2_costmap_layers">' in text


def test_terrain_profile_declares_loam_and_terrain_node_params():
    # loam_interface 把 Point-LIO 输出整理成 terrain_analysis 期望的 registered_scan/lidar_odometry。
    text = _read_terrain_params_text()

    assert "loam_interface:" in text
    assert "terrain_analysis:" in text
    assert "terrain_analysis_ext:" in text
    assert "state_estimation_topic: aft_mapped_to_init" in text
    assert "registered_scan_topic: cloud_registered" in text
    # base_frame / lidar_frame 的具体取值由
    # test_loam_interface_prefix_lands_odom_origin_on_the_ground 负责锁定。
    # 历史上这里曾把上游的 fake_yaw_base/mid360_frame 锁成期望值，把 58° 倾斜的错误
    # 配置固化成回归基线；后来又锁过"两者同名=单位变换"，同样是错的（odom 原点会停在
    # IMU 高度导致高度门错位）。所以本测试只查键存在，不查取值。
    assert "base_frame:" in text
    assert "lidar_frame:" in text


def test_terrain_profile_disables_smac_downsample_guard():
    # NUC dry-run 实测：terrain_map 尚未首帧 current 的异常窗口内，Humble SmacPlanner2D
    # downsample 路径会触发 planner_server SIGSEGV。terrain profile 先用全分辨率规划兜底。
    text = _read_terrain_params_text()

    downsample = re.search(r"downsample_costmap:\s*(\w+)", text)
    assert downsample is not None
    assert downsample.group(1) == "false"


def test_sisyphus_bringup_contains_opt_in_terrain_nodes_only():
    # 默认 launch 行为仍可回退；terrain 节点只挂在 start_terrain_obstacles 分支上。
    launch_file = Path(__file__).parents[1] / "launch" / "sisyphus_bringup.launch.py"
    text = launch_file.read_text(encoding="utf-8")

    assert 'package="loam_interface"' in text
    assert 'package="terrain_analysis"' in text
    assert 'package="terrain_analysis_ext"' in text
    assert "if _is_enabled(start_terrain_obstacles_str):" in text
    assert "nav2_params_terrain.yaml" in text


SIMULATION_PROFILE = "nav2_params_simulation.yaml"

ALL_NAV2_PROFILES = (
    "nav2_params.yaml",
    "nav2_params_terrain.yaml",
    "nav2_params_terrain_static.yaml",
    SIMULATION_PROFILE,
)

TERRAIN_PROFILES = (
    "nav2_params_terrain.yaml",
    "nav2_params_terrain_static.yaml",
    SIMULATION_PROFILE,
)


def _load_profile(name):
    path = Path(__file__).parents[1] / "config" / name
    return yaml.safe_load(path.read_text(encoding="utf-8"))


def test_loam_interface_prefix_lands_odom_origin_on_the_ground():
    # loam_interface 左乘 TF(base_frame <- lidar_frame) 到 Point-LIO 的世界点云与 odom。
    # 该前缀必须是"纯竖直平移 +0.4969"，不是单位变换：
    #   * Point-LIO 做重力对齐，camera_init 的 z 轴已竖直，但原点在 IMU 处（离地 0.4969）。
    #   * 下游 costmap 按**绝对 z** 过滤障碍（intensity_voxel_layer.cpp:147），
    #     terrain_analysis 输出的点也保留绝对 z（terrainAnalysis.cpp:566）。
    #   * 若前缀是单位变换，地面点 z ≈ -0.4969 会被 min_obstacle_height=0.0 全部丢弃，
    #     local 障碍层只剩离地 0.497~0.500 m 的 3 mm 切片，近乎恒空。
    # 这里锁定 frame 取值，几何本身由 sentry_description 的 URDF 测试验证。
    for profile in TERRAIN_PROFILES:
        loam = _load_profile(profile)["loam_interface"]["ros__parameters"]
        # 不能相同：相同即退回单位变换，odom 原点停在 IMU 高度。
        assert loam["base_frame"] != loam["lidar_frame"], profile
        assert loam["base_frame"] == "mid360_imu_ground_frame", profile
        # 不能用 mid360_imu_frame：它带 roll -58.0645°，会把整幅点云倾斜（D1 的老问题）。
        assert loam["lidar_frame"] == "mid360_imu_level_frame", profile
        assert loam["odom_frame"] == "odom", profile


def test_goal_checker_does_not_require_unreachable_yaw():
    # fake_yaw_base 的 yaw 在 pose_adapter 启动时锁定，且 MPPI wz_max 为 0（对称限幅），
    # 底盘无法消除任何目标朝向误差。严格 yaw 容差会让位置已到达的 Goal 永远判不了成功。
    for profile in ALL_NAV2_PROFILES:
        controller = _load_profile(profile)["controller_server"]["ros__parameters"]
        checker_names = controller["goal_checker_plugins"]
        for name in checker_names:
            checker = controller[name]
            if checker["plugin"] == "nav2_controller::PositionGoalChecker":
                continue
            assert checker["yaw_goal_tolerance"] > math.pi, (profile, name)


def test_mppi_keeps_yaw_out_of_nav2_control():
    # 上一个测试的前提：角速度必须仍然锁死，否则 XY-only 容差就不再是正确修法。
    for profile in ALL_NAV2_PROFILES:
        follow_path = _load_profile(profile)["controller_server"]["ros__parameters"]["FollowPath"]
        # Humble ControlConstraints 只有 vx_max/vx_min/vy/wz，wz 对称限幅为 ±wz_max。
        assert follow_path["wz_max"] == 0.0, profile


# Nav2 1.1.20 不读取的键（依据已安装头文件：mppi ControlConstraints 只有
# vx_max/vx_min/vy/wz；ObstaclesCritic 无 weight_ 成员；SmacPlanner2D 无 analytic
# 扩展成员）。写在 YAML 里会被误当成可调参数，调了也不改变行为。
_NAV2_DEAD_KEYS = {
    ("controller_server", "FollowPath"): ("lookahead_dist", "vy_min", "wz_min"),
    ("controller_server", "FollowPath", "ObstaclesCritic"): ("cost_weight",),
    ("planner_server", "GridBased"): (
        "analytic_expansion_ratio",
        "analytic_expansion_max_length",
        "analytic_expansion_max_cost",
        "analytic_expansion_max_cost_override",
    ),
}


def test_nav2_profiles_do_not_carry_keys_humble_ignores():
    overrides = _load_profile("nav2_legacy_validation_overrides.yaml")
    documents = {profile: _load_profile(profile) for profile in ALL_NAV2_PROFILES}
    documents["legacy_validation_overrides"] = overrides
    for name, document in documents.items():
        for (node, *path), keys in _NAV2_DEAD_KEYS.items():
            section = document.get(node, {}).get("ros__parameters", {})
            for part in path:
                section = section.get(part, {})
            for key in keys:
                assert key not in section, (name, node, *path, key)


def test_mppi_has_no_attraction_critic_dead_zone():
    # Humble MPPI 中，GoalCritic 仅在距局部路径终点小于该阈值时启用，
    # PathFollowCritic 则在小于自身阈值时停用。Goal=0.5、PathFollow=1.5 会让
    # 0.5~1.5 m 区间没有任何吸引轨迹靠近目标的 critic，实测表现为横移、绕路或停滞。
    for profile in ALL_NAV2_PROFILES:
        follow_path = _load_profile(profile)["controller_server"]["ros__parameters"][
            "FollowPath"
        ]
        goal_threshold = follow_path["GoalCritic"]["threshold_to_consider"]
        path_follow_threshold = follow_path["PathFollowCritic"][
            "threshold_to_consider"
        ]
        assert goal_threshold >= path_follow_threshold, (
            profile,
            goal_threshold,
            path_follow_threshold,
        )


def test_intensity_voxel_z_range_covers_configured_max_obstacle_height():
    # nav2_voxel_grid 用 uint32 位图存一列，硬上限 16 层，且 IntensityVoxelLayer 把
    # unknown_threshold 算成 cfg + (16 - z_voxels)，所以只能放大 z_resolution。
    # z_voxels * z_resolution 必须覆盖本层声明的 max_obstacle_height，否则高于该
    # 范围的墙体/护栏根本不会进 costmap，而 2.0 m 配置形同虚设。
    for profile in TERRAIN_PROFILES:
        config = _load_profile(profile)
        for costmap_key in ("local_costmap", "global_costmap"):
            layer = config[costmap_key][costmap_key]["ros__parameters"]["intensity_voxel_layer"]
            assert layer["z_voxels"] <= 16, (profile, costmap_key)
            z_span = layer["z_voxels"] * layer["z_resolution"]
            assert z_span >= layer["max_obstacle_height"] - 1e-9, (
                profile,
                costmap_key,
                z_span,
                layer["max_obstacle_height"],
            )


def test_recovery_actions_are_reachable_not_shadowed_by_costmap_clear():
    # ClearEntireCostmap 几乎每 tick 都返回 SUCCESS。若把它和 BackUp/Wait 平铺在
    # ReactiveFallback 下，Fallback 会在第一个成功的子节点短路，BackUp 与 Wait 成为
    # 永不可达的死代码。恢复动作必须挂在 RoundRobin 下才能逐级升级。
    tree_file = Path(__file__).parents[3] / 'config/planning/behavior_trees/navigate_w_recovery.xml'
    root = ET.fromstring(tree_file.read_text(encoding="utf-8"))

    fallbacks = root.iter("ReactiveFallback")
    recovery_fallback = next(fb for fb in fallbacks if fb.get("name") == "RecoveryFallback")

    direct_children = [child.tag for child in recovery_fallback]
    assert "BackUp" not in direct_children
    assert "Wait" not in direct_children
    assert "ClearEntireCostmap" not in direct_children

    round_robin = recovery_fallback.find("RoundRobin")
    assert round_robin is not None
    escalation = [child.tag for child in round_robin]
    assert escalation.index("BackUp") < escalation.index("Wait")
    assert len(list(round_robin.iter("ClearEntireCostmap"))) == 2


def test_map_server_fails_fast_on_missing_map_file():
    # map_server 拿不到 yaml 时不会退出，而是停在 unconfigured 并拖住整个 Nav2
    # lifecycle，现场只能看到"节点起了但一直不 active"。必须在 launch 层直接报错。
    launch_file = Path(__file__).parents[1] / "launch" / "sisyphus_bringup.launch.py"
    text = launch_file.read_text(encoding="utf-8")

    assert "os.path.isfile(map_str)" in text
    assert "start_map_server=true 但地图文件不存在" in text
    assert "_validate_map_yaml(map_str)" in text


def test_map_yaml_validation_resolves_relative_image_and_rejects_missing_asset(tmp_path):
    module = _load_sisyphus_bringup_module()
    map_file = tmp_path / "arena.yaml"
    image_file = tmp_path / "arena.pgm"
    map_file.write_text("image: arena.pgm\nresolution: 0.05\n", encoding="utf-8")
    image_file.write_bytes(b"P5\\n1 1\\n255\\n\\x00")

    module._validate_map_yaml(str(map_file))

    image_file.unlink()
    try:
        module._validate_map_yaml(str(map_file))
    except RuntimeError as exc:
        assert "地图 YAML 引用的图像不存在" in str(exc)
    else:
        raise AssertionError("missing map image must fail fast")


def test_map_yaml_validation_rejects_missing_image_field(tmp_path):
    module = _load_sisyphus_bringup_module()
    map_file = tmp_path / "broken.yaml"
    map_file.write_text("resolution: 0.05\n", encoding="utf-8")

    try:
        module._validate_map_yaml(str(map_file))
    except RuntimeError as exc:
        assert "缺少字符串 image 字段" in str(exc)
    else:
        raise AssertionError("map YAML without image must fail fast")


def _flatten(node, prefix=""):
    """把嵌套 dict 拍平成 {点分路径: 值}，便于逐键比对两个 profile。"""
    flat = {}
    if isinstance(node, dict):
        for key, value in node.items():
            flat.update(_flatten(value, f"{prefix}.{key}" if prefix else str(key)))
    else:
        flat[prefix] = node
    return flat


def test_simulation_profile_only_differs_from_terrain_in_whitelisted_keys():
    # 仿真 profile 由 terrain profile 派生。若两者独立漂移，仿真里"高度门正常"的结论
    # 就不再说明实车正常——而高度门错位恰恰是靠这些数值成立的。这里逐键比对，
    # 只允许白名单内的差异。
    terrain = _flatten(_load_profile("nav2_params_terrain.yaml"))
    simulation = _flatten(_load_profile(SIMULATION_PROFILE))

    assert set(terrain) == set(simulation), set(terrain) ^ set(simulation)

    for path, expected in terrain.items():
        actual = simulation[path]
        if path.endswith(".use_sim_time"):
            # 唯一允许整体翻转的键。
            assert expected is False and actual is True, (path, expected, actual)
            continue
        assert actual == expected, (path, expected, actual)


def test_simulation_profile_keeps_the_height_gate_identical_to_hardware():
    # 显式钉死高度门相关键：这些正是本仿真要验证的对象，任何差异都会让验证失效。
    terrain = _load_profile("nav2_params_terrain.yaml")
    simulation = _load_profile(SIMULATION_PROFILE)

    for costmap_key in ("local_costmap", "global_costmap"):
        t_layer = terrain[costmap_key][costmap_key]["ros__parameters"]["intensity_voxel_layer"]
        s_layer = simulation[costmap_key][costmap_key]["ros__parameters"]["intensity_voxel_layer"]
        for key in (
            "min_obstacle_height",
            "max_obstacle_height",
            "origin_z",
            "z_resolution",
            "z_voxels",
            "min_obstacle_intensity",
        ):
            assert s_layer[key] == t_layer[key], (costmap_key, key)

    t_loam = terrain["loam_interface"]["ros__parameters"]
    s_loam = simulation["loam_interface"]["ros__parameters"]
    assert s_loam["base_frame"] == t_loam["base_frame"]
    assert s_loam["lidar_frame"] == t_loam["lidar_frame"]


def test_simulation_profile_is_selected_when_use_sim_time_is_set():
    # 若不分流，仿真会拿到 use_sim_time: false 的实车 profile：节点用墙钟而 /clock 是
    # 仿真时钟，TF 立刻全部超出容差，现象是"节点都起来了但什么都不工作"。
    module = _load_sisyphus_bringup_module()
    share_dir = "/tmp/sisyphus_nav"

    assert module._select_params_file(share_dir, "", "true", "false", "true").endswith(
        "/config/nav2_params_simulation.yaml"
    )
    # 静态地图策略优先于时钟选择；节点时钟由 launch 单独覆盖。
    assert module._select_params_file(share_dir, "", "true", "true", "true").endswith(
        "/config/nav2_params_terrain_static.yaml"
    )
    # 显式 params_file 仍然最高优先。
    assert (
        module._select_params_file(share_dir, "/tmp/custom.yaml", "true", "true", "true")
        == "/tmp/custom.yaml"
    )
    # 实车路径不受影响。
    assert module._select_params_file(share_dir, "", "true", "false", "false").endswith(
        "/config/nav2_params_terrain.yaml"
    )


def test_obstacles_critic_footprint_mode_matches_costmap_footprint_config():
    # 仿真实测暴露：consider_footprint: true 时 MPPI 的 ObstaclesCritic 要求 costmap
    # 提供 polygon footprint，而本仓两个 costmap 都用 robot_radius。不匹配会让
    # controller_server 在 activate 阶段抛异常，lifecycle_manager 随即 abort 整个
    # bringup——现象是"节点都起来了但全都不 active"，很容易误判成 TF 或时间问题。
    for profile in ALL_NAV2_PROFILES:
        config = _load_profile(profile)
        critic = config["controller_server"]["ros__parameters"]["FollowPath"]["ObstaclesCritic"]
        uses_radius = []
        for costmap_key in ("local_costmap", "global_costmap"):
            params = config[costmap_key][costmap_key]["ros__parameters"]
            uses_radius.append("robot_radius" in params and "footprint" not in params)

        if all(uses_radius):
            assert critic["consider_footprint"] is False, profile
        else:
            # 若哪天改成 polygon footprint，这里允许开启，但两个 costmap 必须都改。
            assert all(not flag for flag in uses_radius), profile
