import importlib.util
from pathlib import Path

import yaml
from launch import LaunchContext
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch.conditions import IfCondition, UnlessCondition
from launch.utilities import perform_substitutions
from launch_ros.actions import Node


def _load_competition_module():
    launch_file = Path(__file__).parents[1] / "launch" / "competition.launch.py"
    spec = importlib.util.spec_from_file_location("competition_launch", launch_file)
    module = importlib.util.module_from_spec(spec)
    assert spec.loader is not None
    spec.loader.exec_module(module)
    return module


def _load_mapping_module():
    launch_file = Path(__file__).parents[1] / "launch" / "mapping.launch.py"
    spec = importlib.util.spec_from_file_location("mapping_launch", launch_file)
    module = importlib.util.module_from_spec(spec)
    assert spec.loader is not None
    spec.loader.exec_module(module)
    return module


def _flatten_entities(entities):
    flattened = []
    for entity in entities:
        flattened.append(entity)
        if isinstance(entity, GroupAction):
            flattened.extend(_flatten_entities(entity.get_sub_entities()))
    return flattened


def _node_executables(entities):
    executables = []
    for entity in entities:
        if isinstance(entity, Node):
            executables.append(str(entity.node_executable))
    return executables


def _include_argument_dict(include_action):
    return {str(key): value for key, value in include_action.launch_arguments}


def _include_path(include_action):
    source = include_action.launch_description_source
    substitutions = getattr(source, "_LaunchDescriptionSource__location", None)
    if substitutions is not None:
        return perform_substitutions(LaunchContext(), substitutions)
    return str(source.location)


def _declare_launch_argument_names(launch_description):
    names = set()
    for entity in launch_description.entities:
        if isinstance(entity, DeclareLaunchArgument):
            names.add(getattr(entity, "name", getattr(entity, "_name", None)))
    return names


def _load_launch_module(name: str):
    launch_file = Path(__file__).parents[1] / "launch" / name
    spec = importlib.util.spec_from_file_location(name.replace(".", "_"), launch_file)
    module = importlib.util.module_from_spec(spec)
    assert spec.loader is not None
    spec.loader.exec_module(module)
    return module


def test_mid360_quality_rule_reaches_mapping_and_navigation():
    for module in (_load_competition_module(), _load_mapping_module()):
        description = module.generate_launch_description()
        argument = next(e for e in description.entities
                        if isinstance(e, DeclareLaunchArgument) and e.name == "mid360_tag_filter")
        assert perform_substitutions(LaunchContext(), argument.default_value) == "strict"
        includes = [e for e in _flatten_entities(description.entities)
                    if isinstance(e, IncludeLaunchDescription)
                    and any(name in _include_path(e)
                            for name in ("localization.launch.py", "/mapping.launch.py"))]
        assert includes
        for policy in ("legacy", "reject_adhesion", "strict"):
            context = LaunchContext()
            context.launch_configurations["mid360_tag_filter"] = policy
            argument.execute(context)
            for include in includes:
                value = _include_argument_dict(include)["mid360_tag_filter"]
                assert value.perform(context) == policy


def test_self_filter_and_mount_reach_both_point_lio_entry_paths():
    for module in (_load_competition_module(), _load_mapping_module()):
        description = module.generate_launch_description()
        arguments = {e.name: e for e in description.entities if isinstance(e, DeclareLaunchArgument)}
        assert perform_substitutions(LaunchContext(), arguments["mid360_self_filter"].default_value) == "configured"
        includes = [e for e in _flatten_entities(description.entities)
                    if isinstance(e, IncludeLaunchDescription)
                    and any(name in _include_path(e)
                            for name in ("localization.launch.py", "/mapping.launch.py"))]
        assert includes
        for profile in ("configured", "off", "chassis_520", "chassis_520_near"):
            context = LaunchContext()
            context.launch_configurations.update(mid360_self_filter=profile, lidar_mount="inverted_520")
            arguments["mid360_self_filter"].execute(context)
            for include in includes:
                values = _include_argument_dict(include)
                assert values["mid360_self_filter"].perform(context) == profile
                assert values["lidar_mount"].perform(context) == "inverted_520"


def test_lidar_mount_reaches_rsp_in_all_real_vehicle_entries():
    context = LaunchContext()
    context.launch_configurations["lidar_mount"] = "inverted_520"

    for name in ("competition.launch.py", "sensor_only.launch.py", "sim_nav.launch.py"):
        module = _load_launch_module(name)
        description = module.generate_launch_description()
        entities = _flatten_entities(description.entities)
        names = _declare_launch_argument_names(description)
        assert "lidar_mount" in names, name

        rsp_includes = [
            entity
            for entity in entities
            if isinstance(entity, IncludeLaunchDescription)
            and "sentry_description" in _include_path(entity)
            and "robot_state_publisher.launch.py" in _include_path(entity)
        ]
        assert len(rsp_includes) == 1, name
        include_args = _include_argument_dict(rsp_includes[0])
        assert "lidar_mount" in include_args, name
        value = include_args["lidar_mount"]
        resolved = value.perform(context) if hasattr(value, "perform") else str(value)
        assert resolved == "inverted_520", name


def test_competition_uses_cmd_vel_adapter_not_legacy_frame_nodes():
    module = _load_competition_module()
    entities = _flatten_entities(module.generate_launch_description().entities)

    executables = _node_executables(entities)

    assert "frame_publisher_node" not in executables
    assert "twist_transformer_node" not in executables

    include_paths = [_include_path(entity) for entity in entities if isinstance(entity, IncludeLaunchDescription)]
    assert any("sentry_frame_adapter" in path and "cmd_vel_adapter.launch.py" in path for path in include_paths)


def test_competition_disables_sisyphus_internal_tf_owners():
    module = _load_competition_module()
    entities = _flatten_entities(module.generate_launch_description().entities)

    sisyphus_includes = [
        entity
        for entity in entities
        if isinstance(entity, IncludeLaunchDescription)
        and "sisyphus_nav" in _include_path(entity)
        and "sisyphus_bringup.launch.py" in _include_path(entity)
    ]

    assert len(sisyphus_includes) == 1
    launch_args = _include_argument_dict(sisyphus_includes[0])

    assert launch_args["start_localization"] == "false"
    assert launch_args["start_odom_bridge"] == "false"
    assert launch_args["start_robot_state_publisher"] == "false"


def test_competition_exposes_and_passes_terrain_obstacle_profile_switch():
    module = _load_competition_module()
    launch_description = module.generate_launch_description()
    entities = _flatten_entities(launch_description.entities)

    names = _declare_launch_argument_names(launch_description)
    assert "start_terrain_obstacles" in names
    assert "nav2_params_file" in names

    sisyphus_includes = [
        entity
        for entity in entities
        if isinstance(entity, IncludeLaunchDescription)
        and "sisyphus_nav" in _include_path(entity)
        and "sisyphus_bringup.launch.py" in _include_path(entity)
    ]

    assert len(sisyphus_includes) == 1
    launch_args = _include_argument_dict(sisyphus_includes[0])

    assert "params_file" in launch_args
    assert "start_terrain_obstacles" in launch_args
    context = LaunchContext()
    context.launch_configurations['robot_radius'] = '0.42'
    assert launch_args['robot_radius'].perform(context) == '0.42'


def test_competition_exposes_legacy_validation_as_explicit_opt_in():
    module = _load_competition_module()
    launch_description = module.generate_launch_description()
    entities = _flatten_entities(launch_description.entities)

    names = _declare_launch_argument_names(launch_description)
    assert {"start_bridge", "cmd_vel_output_topic", "legacy_nav_validation"}.issubset(names)

    adapter_includes = [
        entity
        for entity in entities
        if isinstance(entity, IncludeLaunchDescription)
        and "sentry_frame_adapter" in _include_path(entity)
        and "cmd_vel_adapter.launch.py" in _include_path(entity)
    ]
    assert len(adapter_includes) == 1
    assert "output_cmd_vel_topic" in _include_argument_dict(adapter_includes[0])

    sisyphus_includes = [
        entity
        for entity in entities
        if isinstance(entity, IncludeLaunchDescription)
        and "sisyphus_nav" in _include_path(entity)
        and "sisyphus_bringup.launch.py" in _include_path(entity)
    ]
    assert len(sisyphus_includes) == 1
    assert "legacy_nav_validation" in _include_argument_dict(sisyphus_includes[0])

    source = (Path(__file__).parents[1] / "launch" / "competition.launch.py").read_text(
        encoding="utf-8"
    )
    assert '"start_bridge",\n            default_value="true"' in source
    assert '"cmd_vel_output_topic",\n            default_value="/cmd_vel"' in source
    assert '"legacy_nav_validation",\n            default_value="false"' in source
    assert 'condition=IfCondition(LaunchConfiguration("start_bridge"))' in source


def test_navigation_requires_terrain_and_limits_the_final_command_in_validation():
    """实际求值 include 参数，确保限制接在全部速度汇合之后。"""
    entities = _flatten_entities(_load_competition_module().generate_launch_description().entities)
    gate = next(entity for entity in entities
                if isinstance(entity, IncludeLaunchDescription)
                and "safety_gate.launch.py" in _include_path(entity))
    arguments = _include_argument_dict(gate)
    assert arguments["require_terrain"] == "true"
    for enabled, expected in (("true", (0.35, 0.0)), ("false", (-1.0, -1.0))):
        context = LaunchContext()
        context.launch_configurations["legacy_nav_validation"] = enabled
        values = tuple(float(arguments[name].perform(context)) for name in
                       ("max_planar_speed_mps", "max_angular_speed_radps"))
        assert values == expected


def test_adapter_and_gate_receive_the_top_level_command_timeout_explicitly():
    """adapter、gate、bridge 三段命令超时都取顶层 cmd_vel_timeout_s（默认 0.2 s）。

    09-28 实车参数快照证实 adapter/gate 实际为 0.2；此前它只靠"include 不建作用域、
    顶层同名参数覆盖子 launch 默认 0.5"的隐式行为成立。以后若把 include 包进
    GroupAction，会静默退回 0.5。显式传参后由本测试锁定。
    """
    module = _load_competition_module()
    launch_description = module.generate_launch_description()
    assert _declared_defaults(launch_description)["cmd_vel_timeout_s"] == "0.2"
    entities = _flatten_entities(launch_description.entities)
    context = LaunchContext()
    context.launch_configurations["cmd_vel_timeout_s"] = "0.2"
    for launch_name in ("cmd_vel_adapter.launch.py", "safety_gate.launch.py", "sentry_bridge.launch.py"):
        include = next(entity for entity in entities
                       if isinstance(entity, IncludeLaunchDescription)
                       and launch_name in _include_path(entity))
        value = _include_argument_dict(include)["cmd_vel_timeout_s"]
        resolved = perform_substitutions(context, value if isinstance(value, list) else [value])
        assert float(resolved) == 0.2, launch_name


def test_competition_passes_localization_mode_to_localization_launch():
    module = _load_competition_module()
    launch_description = module.generate_launch_description()
    entities = _flatten_entities(launch_description.entities)

    names = _declare_launch_argument_names(launch_description)
    assert "localization_mode" in names

    localization_includes = [
        entity
        for entity in entities
        if isinstance(entity, IncludeLaunchDescription)
        and "sentry_localization" in _include_path(entity)
        and "localization.launch.py" in _include_path(entity)
    ]

    assert len(localization_includes) == 1
    launch_args = _include_argument_dict(localization_includes[0])

    assert "localization_mode" in launch_args


def test_competition_has_real_mapping_branch_not_placeholder():
    module = _load_competition_module()
    launch_description = module.generate_launch_description()
    entities = _flatten_entities(launch_description.entities)

    executables = _node_executables(entities)
    assert "slam_placeholder" not in executables

    mapping_includes = [
        entity
        for entity in entities
        if isinstance(entity, IncludeLaunchDescription)
        and "sentry_bringup" in _include_path(entity)
        and "mapping.launch.py" in _include_path(entity)
    ]
    assert len(mapping_includes) == 1


def test_competition_defaults_to_lio_only_with_static_map_switch():
    module = _load_competition_module()
    launch_description = module.generate_launch_description()
    names = _declare_launch_argument_names(launch_description)

    assert "use_static_map" in names
    source = (Path(__file__).parents[1] / "launch" / "competition.launch.py").read_text(
        encoding="utf-8"
    )
    assert '"localization_mode",\n            default_value="lio_only"' in source
    assert '"use_static_map",\n            default_value="true"' in source


def test_slam_branch_selects_lio_only_mapping_and_excludes_navigation_owners():
    module = _load_competition_module()
    launch_description = module.generate_launch_description()
    entities = launch_description.entities

    mapping_include = next(
        entity
        for entity in entities
        if isinstance(entity, IncludeLaunchDescription)
        and "mapping.launch.py" in _include_path(entity)
    )
    mapping_condition = mapping_include.condition
    assert isinstance(mapping_condition, IfCondition)

    navigation_groups = [
        entity
        for entity in entities
        if isinstance(entity, GroupAction)
        and isinstance(entity.condition, UnlessCondition)
    ]
    assert len(navigation_groups) >= 3, (
        "slam=false 的 adapter/safety/localization/nav/bridge 组必须受 UnlessCondition 控制"
    )

    mapping_module = _load_mapping_module()
    mapping_entities = _flatten_entities(mapping_module.generate_launch_description().entities)
    localization_include = next(
        entity
        for entity in mapping_entities
        if isinstance(entity, IncludeLaunchDescription)
        and "sentry_localization" in _include_path(entity)
        and "localization.launch.py" in _include_path(entity)
    )
    assert _include_argument_dict(localization_include)["localization_mode"] == "lio_only"
    assert not any(
        isinstance(entity, Node)
        and str(entity.node_package) in {"sentry_bridge", "sisyphus_nav"}
        for entity in mapping_entities
    )


def test_mapping_launch_contains_grid_mapping_chain():
    module = _load_mapping_module()
    entities = _flatten_entities(module.generate_launch_description().entities)
    executables = set(_node_executables(entities))

    assert "pointcloud_to_laserscan_node" in executables
    assert "mapping_scan_gate" in executables
    assert "sync_slam_toolbox_node" in executables
    assert "terrainAnalysis" in executables
    assert "terrainAnalysisExt" in executables


def test_mapping_to_navigation_map_transaction_contract_is_explicit():
    competition = _load_competition_module()
    competition_entities = competition.generate_launch_description().entities
    mapping_include = next(
        entity
        for entity in competition_entities
        if isinstance(entity, IncludeLaunchDescription)
        and "mapping.launch.py" in _include_path(entity)
    )
    assert isinstance(mapping_include.condition, IfCondition)

    navigation_groups = [
        entity
        for entity in competition_entities
        if isinstance(entity, GroupAction)
        and isinstance(entity.condition, UnlessCondition)
    ]
    assert navigation_groups

    mapping = _load_mapping_module()
    mapping_entities = _flatten_entities(mapping.generate_launch_description().entities)
    localization_include = next(
        entity
        for entity in mapping_entities
        if isinstance(entity, IncludeLaunchDescription)
        and "localization.launch.py" in _include_path(entity)
    )
    assert _include_argument_dict(localization_include)["localization_mode"] == "lio_only"

    root = Path(__file__).parents[3]
    nav_source = (root / "nav.sh").read_text(encoding="utf-8") + "\n".join(
        p.read_text(encoding="utf-8") for p in sorted((root/"scripts/nav").glob("*.sh")))
    for command in ("cmd_export_map() (", "cmd_deploy_map() (", "cmd_activate_slam() ("):
        assert command in nav_source


def test_mapping_slam_toolbox_does_not_own_localization_tf():
    config = yaml.safe_load(
        (
            Path(__file__).parents[2]
            / "sentry_localization"
            / "config"
            / "slam_toolbox_lio_mapping.yaml"
        ).read_text(encoding="utf-8")
    )["slam_toolbox"]["ros__parameters"]

    assert config["transform_publish_period"] == 0.0
    assert config["use_scan_matching"] is False
    assert config["do_loop_closing"] is False
    assert config["base_frame"] == "fake_yaw_base"


def test_mapping_projection_profile_is_lab_tunable_and_finite_range():
    config = yaml.safe_load(
        (
            Path(__file__).parents[2]
            / "sentry_localization"
            / "config"
            / "mapping_projection.yaml"
        ).read_text(encoding="utf-8")
    )["mapping_pointcloud_to_laserscan"]["ros__parameters"]

    assert config["target_frame"] == "fake_yaw_base"
    # terrain intensity 表示离地高度；转换后的绝对 z 只作宽范围异常限制。
    assert config["min_intensity"] == 0.05
    assert config["max_intensity"] == 0.65
    assert config["min_height"] < 0.0
    assert config["max_height"] > 1.5
    assert abs(config["angle_increment"] - 0.0174533) < 1e-9
    assert config["range_min"] == 0.4
    assert config["range_max"] == 6.0


def test_competition_scopes_sensor_pipeline_input_cloud_argument():
    module = _load_competition_module()
    launch_description = module.generate_launch_description()

    sensor_groups = []
    for entity in launch_description.entities:
        if not isinstance(entity, GroupAction):
            continue
        sub_includes = [
            sub_entity
            for sub_entity in _flatten_entities(entity.get_sub_entities())
            if isinstance(sub_entity, IncludeLaunchDescription)
        ]
        if any(
            "sentry_sensor_pipeline" in _include_path(include)
            and "mid360_pipeline.launch.py" in _include_path(include)
            for include in sub_includes
        ):
            sensor_groups.append(entity)

    assert len(sensor_groups) == 1
    assert getattr(sensor_groups[0], "_GroupAction__scoped") is True

    sensor_includes = [
        entity
        for entity in _flatten_entities(sensor_groups[0].get_sub_entities())
        if isinstance(entity, IncludeLaunchDescription)
        and "mid360_pipeline.launch.py" in _include_path(entity)
    ]
    assert len(sensor_includes) == 1
    input_cloud_topic = _include_argument_dict(sensor_includes[0])["input_cloud_topic"]
    assert len(input_cloud_topic.variable_name) == 1
    assert input_cloud_topic.variable_name[0].text == "livox_topic"

    entities = _flatten_entities(launch_description.entities)
    localization_includes = [
        entity
        for entity in entities
        if isinstance(entity, IncludeLaunchDescription)
        and "sentry_localization" in _include_path(entity)
        and "localization.launch.py" in _include_path(entity)
    ]

    assert len(localization_includes) == 1
    assert "input_cloud_topic" not in _include_argument_dict(localization_includes[0])


def _declared_defaults(launch_description):
    defaults = {}
    context = LaunchContext()
    for entity in launch_description.entities:
        if isinstance(entity, DeclareLaunchArgument):
            name = getattr(entity, "name", getattr(entity, "_name", None))
            defaults[name] = perform_substitutions(context, entity.default_value)
    return defaults


def test_default_world_resolves_to_an_existing_map():
    # use_static_map 默认 true，map_server 拿不到地图不会退出而是停在 unconfigured，
    # 拖住整个 Nav2 lifecycle。旧默认 world="corridor" 在仓内没有对应 yaml/pgm，
    # 完全默认启动无法自洽。默认 world 必须指向真实存在的地图 stem。
    module = _load_competition_module()
    defaults = _declared_defaults(module.generate_launch_description())

    world = defaults["world"]
    mode = defaults["mode"]
    maps_dir = (
        Path(__file__).parents[2] / "sentry_localization" / "maps" / mode
    )
    assert (maps_dir / f"{world}.yaml").is_file(), f"缺少地图 {maps_dir}/{world}.yaml"
    assert (maps_dir / f"{world}.pgm").is_file(), f"缺少地图 {maps_dir}/{world}.pgm"


def test_legacy_decision_spin_goes_through_type_bridge():
    # legacy sentry_decision 发布 example_interfaces/Float32 的 cmd_spin，而本仓契约
    # （NAVIGATION_INTERFACE §3.2）与 cmd_vel_adapter 都要求 std_msgs/Float64——跨包
    # 跨类型，topic 根本不会连接；且状态机只在状态切换时发一次，远低于 adapter 的
    # spin_timeout。因此 legacy 输出必须 remap 到 cmd_spin_legacy，由 cmd_spin_bridge
    # 转换类型并定频重发，且两者生命周期一致。
    module = _load_competition_module()
    entities = _flatten_entities(module.generate_launch_description().entities)

    decision = next(
        entity
        for entity in entities
        if isinstance(entity, Node) and "sentry_decision" in str(entity.node_package)
    )
    context = LaunchContext()
    remaps = [
        (perform_substitutions(context, list(src)), perform_substitutions(context, list(dst)))
        for src, dst in (decision._Node__remappings or [])
    ]
    assert ("cmd_spin", "cmd_spin_legacy") in remaps

    assert "cmd_spin_bridge_node" in _node_executables(entities)

    source = (Path(__file__).parents[1] / "launch" / "competition.launch.py").read_text(
        encoding="utf-8"
    )
    # 桥必须和 legacy decision 挂同一个开关，否则默认链会多出一个空转节点。
    assert source.count('IfCondition(LaunchConfiguration("start_legacy_decision"))') == 2


def test_safety_gate_sits_between_the_adapter_and_the_bridge():
    """实车速度链必须**穿过** safety_gate，不能绕过它。

    位置在 `cmd_vel_adapter` 之后是刻意的：adapter 是 `/cmd_spin` 的汇入点，门若放在
    它之前，自旋注入的 `angular.z` 会绕过门。红线 4 不受影响 —— 门只做零/透传。

    中间话题 `/cmd_vel_gated` 刻意**不做成参数**：若可配，就有人会把它配成等于
    `cmd_vel_output_topic`，那样 adapter 的输出直达 bridge，门自己短路 —— 而它照样
    发布状态、照样"工作"，没人会发现。
    """
    source = (Path(__file__).parents[1] / "launch" / "competition.launch.py").read_text(
        encoding="utf-8"
    )
    assert "safety_gate.launch.py" in source
    # adapter 的输出必须是中间话题，而不是对外的 cmd_vel_output_topic。
    assert '"output_cmd_vel_topic": "/cmd_vel_gated"' in source
    # 门的输入接中间话题，输出才是对外话题。
    assert '"input_cmd_vel_topic": "/cmd_vel_gated"' in source
    assert '"output_cmd_vel_topic": LaunchConfiguration("cmd_vel_output_topic")' in source
    # 装配顺序：adapter 在门之前。
    assert source.index("cmd_vel_adapter,") < source.index("safety_gate,")


def test_real_vehicle_safety_gate_requires_the_bridge_by_default():
    """实车必须默认要求 BridgeStatus 参与许可 —— 与仿真相反。

    仿真链没有 sentry_bridge，要求它会让门永久拒绝，所以仿真默认 false。
    实车有 bridge，它的状态是"速度到底有没有下发到底盘"的唯一信号，必须参与。

    后果要清楚：默认 mock 模式下 sentry_bridge 不访问设备，BridgeStatus 会保持 degraded；
    **所以默认配置下门会拒绝放行**。真实串口模式的软件行为已覆盖，但 CDC/电控互操作仍待硬件
    联调。这是有意的 fail-closed，不是缺陷 —— 宁可不动，也不在真实下发链路未确认时假装能动。
    """
    module = _load_competition_module()
    launch_description = module.generate_launch_description()
    declared = {
        entity.name: entity
        for entity in launch_description.entities
        if isinstance(entity, DeclareLaunchArgument)
    }
    assert "gate_require_bridge" in declared, "实车入口必须显式声明 gate_require_bridge"
    assert declared["gate_require_bridge"].default_value[0].text == "true", (
        "实车默认必须要求 bridge 状态参与许可"
    )
    assert "enable_safety_gate" in declared
    assert declared["enable_safety_gate"].default_value[0].text == "true", (
        "safety gate 默认必须启用；关闭只应用于对照实验"
    )


def test_real_vehicle_entries_leave_localization_on_wall_clock():
    """实车两个入口**不该**给 localization 传 `use_sim_time` —— 默认 false 才是对的。

    此前 HANDOFF 把"`mapping.launch.py` 没把 `use_sim_time` 透传给 localization"记成
    遗留缺陷。核查后**那条记录是错的**：`competition.launch.py` 与 `mapping.launch.py`
    都是实车入口、全文不出现 `use_sim_time`，而 `localization.launch.py` 的
    `DeclareLaunchArgument` 默认值正是 `false`。所以不传等于传 false，行为正确。

    真正出过事的是反向：`simulation_bringup` 传了 `use_sim_time:="true"` 而
    `localization.launch.py` 当时**没声明**这个参数 —— ROS 2 launch 对未声明参数静默
    忽略，于是 `/localization/status` 恒 degraded（2026-08-05 修）。

    这条测试锁住"实车入口保持 wall clock"，避免有人为了"一致性"给它加上 sim time。
    """
    for name in ("competition.launch.py", "mapping.launch.py"):
        source = (Path(__file__).parents[1] / "launch" / name).read_text(encoding="utf-8")
        assert "use_sim_time" not in source, (
            f"{name} 是实车入口，不应出现 use_sim_time；"
            "localization.launch.py 的默认值 false 已经是正确行为"
        )


def test_competition_passes_complete_wire_v3_bridge_contract():
    module = _load_competition_module()
    entities = _flatten_entities(module.generate_launch_description().entities)

    bridge_includes = [
        entity
        for entity in entities
        if isinstance(entity, IncludeLaunchDescription)
        and "sentry_bridge" in _include_path(entity)
        and "sentry_bridge.launch.py" in _include_path(entity)
    ]
    assert len(bridge_includes) == 1
    bridge_args = _include_argument_dict(bridge_includes[0])
    expected = {
        "use_serial",
        "mock_serial",
        "device_name",
        "baudrate",
        "status_rate_hz",
        "gimbal_rate_hz",
        "chassis_tx_rate_hz",
        "gimbal_tx_rate_hz",
        "decision_tx_rate_hz",
        "cmd_vel_timeout_s",
        "gimbal_cmd_timeout_s",
        "decision_timeout_s",
        "uplink_timeout_s",
        "shoot_state_timeout_s",
        "decision_default_permit",
        "publish_gimbal_frame_feedback",
    }
    assert expected.issubset(bridge_args)


def test_bridge_reports_link_health_from_real_serial():
    """sentry_bridge 已实现真串口 I/O（协议包内 PROTOCOL.md wire v3）。

    此前本测试断言的是"无串口时必须大声报错"（`NO serial I/O implemented` + 周期 ERROR）。
    真串口落地后那条自白日志不再存在，改为断言**降级状态的来源是真实链路事实**：
    端口是否打开、上行帧是否新鲜、协议版本是否匹配。

    这条仍然重要的理由不变：`gate_require_bridge` 实车默认 true，bridge 自报 degraded
    时 safety_gate 会拒绝放行，而"为什么门不放行"必须能从 BridgeStatus.diagnostic 直接
    读出来，否则现场会把串口未接通误判成导航故障。
    """
    source = (
        Path(__file__).parents[2] / "sentry_bridge" / "src" / "sentry_bridge_node.cpp"
    ).read_text(encoding="utf-8")

    # degraded 必须由真实链路事实决定，而不是"是否请求了真串口"这种静态判断
    assert "status.online = port_.isOpen() && link_status_fresh && proto_version_mismatch_ == 0" in source
    assert "status.degraded = !status.online || timeout_flags_ != 0U || invalid_timeout_flags_ != 0U" in source
    assert "last_link_status_time_ = stamp" in source
    assert "last_uplink_time_ = stamp" not in source
    assert 'create_service<std_srvs::srv::Trigger>' in source
    assert '"~/reset_link_status"' in source
    assert "finiteChassisCommand" in source
    assert "finiteGimbalCommand" in source
    assert "shoot_state_timeout_s" in source
    assert "shootStateFresh" in source
    assert "b2_stale" in source
    assert "invalid timeout_flags" in source
    assert "reserved bits" in source

    # 打不开端口 / 版本不符 / 无有效 B3，三种降级原因都必须能从 diagnostic 区分出来
    for reason in ('"port closed (" + device_name_ + ")"', '"proto_version mismatch"',
                   '"no valid B3 link status"'):
        assert reason in source, f"diagnostic 必须能表达降级原因 {reason}"

    # 协议 §9 诊断计数器必须进 diagnostic，否则"串口稳不稳"只能靠体感
    for counter in ("parser_slides", "crc_failures", "length_mismatches",
                    "unknown_headers", "parser_overflows"):
        assert counter in source, f"缺少 §9 计数器 {counter}"

    # 打不开端口时不得 throw：进程活着才能在设备恢复后自愈，而 fail-closed 由门保证
    assert "reopen_timer_" in source


def test_chassis_feedback_never_reaches_the_realtime_control_chain():
    """协议 §6.6.1 ③ 的红线保护。

    `0xB4 ChassisState` 的云台系反变换结果（`chassis/feedback_gimbal_frame`）只允许进
    诊断与决策消费者。一旦它进了 cmd_vel_adapter / safety_gate / Nav2，就把编码器角引入了
    实时控制链，破坏 fake_yaw 架构刻意维持的"导航链对底盘朝向无感知"——那是 pose_adapter
    把 `fake_yaw_base` 锁在启动常量 `yaw_init` 上专门要达到的效果。

    这条用静态检查而非运行时断言，因为它要防的是"以后有人顺手订阅一下"。
    """
    forbidden_topic = "chassis/feedback_gimbal_frame"
    consumers = (
        Path(__file__).parents[2] / "sentry_frame_adapter",
        Path(__file__).parents[2] / "sisyphus_nav",
    )
    offenders = []
    for root in consumers:
        if not root.exists():
            continue
        for path in root.rglob("*"):
            if path.suffix not in {".cpp", ".hpp", ".py", ".yaml", ".xml"}:
                continue
            if "build" in path.parts or "install" in path.parts:
                continue
            if forbidden_topic in path.read_text(encoding="utf-8", errors="ignore"):
                offenders.append(str(path))
    assert not offenders, (
        f"实时控制链不得引用 {forbidden_topic}（协议 §6.6.1 ③）；违规文件：{offenders}"
    )

    # 反向确认：bridge 侧确实用的是独立话题名，没有复用现役话题
    bridge_source = (
        Path(__file__).parents[2] / "sentry_bridge" / "src" / "sentry_bridge_node.cpp"
    ).read_text(encoding="utf-8")
    assert f'"{forbidden_topic}"' in bridge_source
    assert '"chassis/state"' in bridge_source, "底盘系原始值必须发在独立话题上"
