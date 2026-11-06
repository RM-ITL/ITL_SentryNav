import importlib.util
from pathlib import Path

import yaml
import pytest

from launch import LaunchContext
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.utilities import perform_substitutions
from launch_ros.actions import Node
from launch_ros.utilities import evaluate_parameters


def _load_localization_module():
    launch_file = Path(__file__).parents[1] / "launch" / "localization.launch.py"
    spec = importlib.util.spec_from_file_location("sentry_localization_launch", launch_file)
    module = importlib.util.module_from_spec(spec)
    assert spec.loader is not None
    spec.loader.exec_module(module)
    return module


def _as_string(value, context):
    if hasattr(value, 'evaluate'):
        result=value.evaluate(context)
        return str(result).lower() if isinstance(result,bool) else str(result)
    if isinstance(value, tuple):
        return perform_substitutions(context, list(value))
    if hasattr(value, "perform"):
        return perform_substitutions(context, [value])
    return str(value)


def _node_parameter(node, context, wanted_name):
    for param_map in getattr(node, "_Node__parameters"):
        # parameters 列表里可能混有 ParameterFile（yaml 路径），它没有 .items()。
        # Point-LIO 就是这种形态：yaml 提供主体，后面追加一个 dict 覆盖同名项。
        if not hasattr(param_map, "items"):
            continue
        for key, value in param_map.items():
            if _as_string(key, context) == wanted_name:
                return _as_string(value, context)
    raise AssertionError(f"missing node parameter: {wanted_name}")


def _canonical_parameter_value(value):
    return value.splitlines()[0].strip()


def _declare_launch_argument_names(launch_description):
    names = set()
    for entity in launch_description.entities:
        if isinstance(entity, DeclareLaunchArgument):
            names.add(getattr(entity, "name", getattr(entity, "_name", None)))
    return names


def _nodes_by_executable(entities, executable, context=None):
    context = context or LaunchContext()
    for entity in entities:
        if isinstance(entity, DeclareLaunchArgument):
            entity.execute(context)
    expanded = []
    for entity in entities:
        if isinstance(entity, OpaqueFunction):
            expanded.extend(entity.execute(context) or [])
        else:
            expanded.append(entity)
    return [
        entity
        for entity in expanded
        if isinstance(entity, Node) and str(entity.node_executable) == executable
    ]


def test_mid360_quality_rule_default_and_overrides_reach_point_lio():
    module = _load_localization_module()
    entities = module.generate_launch_description().entities
    argument = next(e for e in entities if isinstance(e, DeclareLaunchArgument)
                    and e.name == "mid360_tag_filter")
    assert perform_substitutions(LaunchContext(), argument.default_value) == "strict"
    for policy in ("legacy", "reject_adhesion", "strict"):
        # ParameterValue caches its first evaluation; each switch starts a fresh launch.
        entities = module.generate_launch_description().entities
        context = LaunchContext()
        context.launch_configurations.update(
            mid360_tag_filter=policy, use_sim_time="false", initialize_gyro_bias="false")
        node = _nodes_by_executable(entities, "pointlio_mapping", context)[0]
        argument.execute(context)
        dictionaries = [p for p in node._Node__parameters if hasattr(p, "items")]
        params = evaluate_parameters(context, dictionaries)
        assert params[-1]["preprocess.mid360_tag_filter"] == policy
    config = yaml.safe_load((Path(__file__).parents[3] / 'config/localization/point_lio_mid360.yaml').read_text())
    assert config["/**"]["ros__parameters"]["preprocess"]["mid360_tag_filter"] == "strict"


def test_self_filter_profile_overlay_off_override_and_mount_rejection():
    module = _load_localization_module()
    for profile in ("configured", "off", "chassis_520", "chassis_520_near"):
        context = LaunchContext()
        context.launch_configurations.update(
            mid360_self_filter=profile, lidar_mount="inverted_520")
        node = _nodes_by_executable(
            module.generate_launch_description().entities, "pointlio_mapping", context)[0]
        parameters = evaluate_parameters(context, node._Node__parameters)
        files = [p for p in parameters if isinstance(p, Path)]
        assert len(files) == (2 if profile.startswith("chassis_520") else 1)
        if profile == "off":
            assert any(isinstance(p, dict) and p.get("preprocess.self_filter_enable") is False
                       for p in parameters)
        elif profile == "chassis_520":
            config = yaml.safe_load(files[-1].read_text())["/**"]["ros__parameters"]["preprocess"]
            assert config["self_filter_enable"] is True
            assert "self_filter_boxes" not in config
            x, y, radius, bottom, top = config["self_filter_cylinders"]
            assert x == y == 0
            assert .260 ** 2 + .250 ** 2 <= radius ** 2
            assert radius < .362
            assert bottom == pytest.approx(.520 - .210)
            assert top == pytest.approx(.520)
        elif profile == "chassis_520_near":
            config = yaml.safe_load(files[-1].read_text())["/**"]["ros__parameters"]["preprocess"]
            assert files[-1].name == "self_filter_chassis_520_near.yaml"
            assert config["self_filter_enable"] is True
            assert "self_filter_boxes" not in config
            x, y, radius, bottom, top = config["self_filter_cylinders"]
            assert x == y == 0
            # 锁定本次候选数值；这里验证配置契约，不代表现场效果验收。
            assert radius == pytest.approx(.55)
            assert bottom == pytest.approx(.520 - .210)
            assert top == pytest.approx(.520)
    for profile in ("chassis_520", "chassis_520_near"):
        context = LaunchContext()
        context.launch_configurations.update(mid360_self_filter=profile, lidar_mount="legacy")
        with pytest.raises(RuntimeError, match="inverted_520"):
            _nodes_by_executable(module.generate_launch_description().entities, "pointlio_mapping", context)


@pytest.mark.parametrize("profile", ["chassis_520", "chassis_520_near"])
def test_missing_self_filter_profile_fails_instead_of_silently_disabling(monkeypatch, tmp_path, profile):
    module = _load_localization_module()
    monkeypatch.setattr(module, "get_package_share_directory", lambda _: str(tmp_path))
    context = LaunchContext()
    context.launch_configurations.update(mid360_self_filter=profile, lidar_mount="inverted_520")
    with pytest.raises(RuntimeError, match="自车过滤配置未安装"):
        _nodes_by_executable(module.generate_launch_description().entities, "pointlio_mapping", context)


def test_point_lio_exposes_gyro_bias_ab_switch_without_changing_default():
    module = _load_localization_module()
    launch_description = module.generate_launch_description()
    entities = launch_description.entities
    context = LaunchContext()

    # 1) launch 参数声明存在且默认 false；生产入口不改变上游 bg=0 行为。
    arg = next(
        entity
        for entity in entities
        if isinstance(entity, DeclareLaunchArgument)
        and getattr(entity, "name", getattr(entity, "_name", None)) == "initialize_gyro_bias"
    )
    assert perform_substitutions(context, arg.default_value) == "false"

    # 2) point_lio 节点的参数表确实携带该键，且通过 bool 类型化 ParameterValue 透传。
    point_lio_nodes = _nodes_by_executable(entities, "pointlio_mapping")
    assert len(point_lio_nodes) == 1
    parameter_keys = set()
    for param_map in getattr(point_lio_nodes[0], "_Node__parameters"):
        if hasattr(param_map, "items"):
            parameter_keys.update(
                key if isinstance(key, str) else _as_string(key, context)
                for key in param_map
            )
    assert "mapping.initialize_gyro_bias" in parameter_keys
    launch_source = (
        Path(__file__).parents[1] / "launch" / "localization.launch.py"
    ).read_text(encoding="utf-8")
    assert '"mapping.initialize_gyro_bias": ParameterValue(' in launch_source
    assert "value_type=bool" in launch_source

    # 3) 生产 yaml 默认关闭。
    config = yaml.safe_load(
        (Path(__file__).parents[3] / 'config/localization/point_lio_mid360.yaml').read_text(
            encoding="utf-8"
        )
    )
    assert config["/**"]["ros__parameters"]["mapping"]["initialize_gyro_bias"] is False


def test_pose_adapter_publishes_nav2_odom_topic():
    module = _load_localization_module()
    entities = module.generate_launch_description().entities
    context = LaunchContext()

    pose_adapter_nodes = _nodes_by_executable(entities, "pose_adapter_node")

    assert len(pose_adapter_nodes) == 1
    assert _canonical_parameter_value(
        _node_parameter(pose_adapter_nodes[0], context, "output_odom_topic")
    ) == "/odom"


def test_pose_adapter_uses_point_lio_imu_body_frame_by_default():
    module = _load_localization_module()
    launch_description = module.generate_launch_description()
    entities = launch_description.entities
    context = LaunchContext()
    context.launch_configurations["lio_body_frame"] = "mid360_imu_frame"

    assert "lio_body_frame" in _declare_launch_argument_names(launch_description)

    pose_adapter_nodes = _nodes_by_executable(entities, "pose_adapter_node")
    assert len(pose_adapter_nodes) == 1
    assert _canonical_parameter_value(
        _node_parameter(pose_adapter_nodes[0], context, "lio_body_frame")
    ) == "mid360_imu_frame"


def test_pose_adapter_checks_point_lio_message_frame_contract():
    module = _load_localization_module()
    launch_description = module.generate_launch_description()
    entities = launch_description.entities
    context = LaunchContext()
    context.launch_configurations["expected_lio_parent_frame_id"] = "camera_init"
    context.launch_configurations["expected_lio_child_frame_id"] = "body"

    argument_names = _declare_launch_argument_names(launch_description)
    assert "expected_lio_parent_frame_id" in argument_names
    assert "expected_lio_child_frame_id" in argument_names

    pose_adapter_nodes = _nodes_by_executable(entities, "pose_adapter_node")
    assert len(pose_adapter_nodes) == 1
    assert _canonical_parameter_value(
        _node_parameter(
            pose_adapter_nodes[0], context, "expected_lio_parent_frame_id"
        )
    ) == "camera_init"
    assert _canonical_parameter_value(
        _node_parameter(
            pose_adapter_nodes[0], context, "expected_lio_child_frame_id"
        )
    ) == "body"


def test_pose_adapter_node_default_matches_nav2_odom_contract():
    package_dir = Path(__file__).parents[1]
    node_source = package_dir / "src" / "pose_adapter_node.cpp"
    node_header = package_dir / "include" / "sentry_localization" / "pose_adapter_node.hpp"

    assert 'declare_parameter<std::string>("output_odom_topic", "/odom")' in node_source.read_text(encoding="utf-8")
    assert 'declare_parameter<std::string>("lio_body_frame", "mid360_imu_frame")' in node_source.read_text(encoding="utf-8")
    assert "/localization/odom" not in node_header.read_text(encoding="utf-8")


def _point_lio_config():
    path = Path(__file__).parents[3] / 'config/localization/point_lio_mid360.yaml'
    return yaml.safe_load(path.read_text(encoding='utf-8'))


def test_point_lio_consumes_normalized_mid360_imu():
    assert _point_lio_config()['/**']['ros__parameters']['common']['imu_topic'] == '/sensor/mid360/imu'


def test_point_lio_gravity_matches_odom_vertical_and_livox_acceleration_units():
    mapping = _point_lio_config()['/**']['ros__parameters']['mapping']
    assert mapping['acc_norm'] == 1.0
    assert mapping['gravity'] == [0.0, 0.0, -9.81]
    assert mapping['gravity_init'] == [0.0, 0.0, -9.81]


def test_point_lio_production_config_disables_unbounded_pcd_accumulation():
    assert _point_lio_config()['/**']['ros__parameters']['pcd_save']['pcd_save_en'] is False


def test_localization_defaults_to_lio_only_and_wall_clock():
    module = _load_localization_module()
    launch_description = module.generate_launch_description()
    context = LaunchContext()
    defaults = {
        getattr(entity, "name", getattr(entity, "_name", None)): perform_substitutions(
            context, entity.default_value
        )
        for entity in launch_description.entities
        if isinstance(entity, DeclareLaunchArgument)
    }

    assert defaults["localization_mode"] == "lio_only"
    assert defaults["use_sim_time"] == "false"


def test_localization_mode_switches_map_to_odom_owner():
    module = _load_localization_module()
    launch_description = module.generate_launch_description()
    entities = launch_description.entities

    assert "localization_mode" in _declare_launch_argument_names(launch_description)

    gicp_nodes = _nodes_by_executable(entities, "small_gicp_relocalization_node")
    static_tf_nodes = _nodes_by_executable(entities, "static_transform_publisher")

    assert len(gicp_nodes) == 1
    assert len(static_tf_nodes) == 1

    relocalization_context = LaunchContext()
    relocalization_context.launch_configurations["localization_mode"] = "relocalization"
    assert gicp_nodes[0].condition.evaluate(relocalization_context) is True
    assert static_tf_nodes[0].condition.evaluate(relocalization_context) is False

    lio_only_context = LaunchContext()
    lio_only_context.launch_configurations["localization_mode"] = "lio_only"
    lio_only_context.launch_configurations["map_frame"] = "map"
    lio_only_context.launch_configurations["odom_frame"] = "odom"
    assert gicp_nodes[0].condition.evaluate(lio_only_context) is False
    assert static_tf_nodes[0].condition.evaluate(lio_only_context) is True

    static_tf_args = [
        _as_string(argument, lio_only_context)
        for argument in getattr(static_tf_nodes[0], "_Node__arguments")
    ]
    assert static_tf_args == ["--frame-id", "map", "--child-frame-id", "odom"]


def _gicp_source_text():
    path = (
        Path(__file__).parents[2]
        / "small_gicp_relocalization"
        / "src"
        / "small_gicp_relocalization.cpp"
    )
    return path.read_text(encoding="utf-8")


def test_relocalization_is_fail_closed_not_fail_open():
    # 上游 publishTransform 只挡 result_t_.matrix().isZero()，而 result_t_ 初值是单位阵：
    # 缺 PCD / GICP 不收敛 / 结果早已过期时仍会持续广播恒等 map->odom，让下游误判
    # "重定位有效"。本仓 fork 必须要求：先验地图有效 + 至少一次通过跳变门控的配准 +
    # 结果新鲜，三者缺一即拒绝发布。
    text = _gicp_source_text()

    assert "if (!global_map_valid_)" in text
    assert "if (!registration_valid_ || last_registration_time_.nanoseconds() == 0)" in text
    assert "registration_age > registration_timeout_" in text
    # 空图也必须视为无效，而不是只挡文件读失败。
    assert "global_map_->points.empty()" in text
    # 收敛不等于正确：错误局部极小值也会 converged，需要位姿跳变门控。
    assert "max_correction_translation_" in text
    assert "max_correction_rotation_" in text


def test_relocalization_does_not_block_forever_on_missing_tf():
    # 上游 loadGlobalMap 里是 while(true) 死等 TF，构造函数永不返回，节点既不 spin
    # 也无法被 SIGINT 干净打断。必须限次重试并在超时后 fail-closed。
    text = _gicp_source_text()

    code_lines = [
        line for line in text.splitlines() if not line.lstrip().startswith("//")
    ]
    code = "\n".join(code_lines)

    assert "while (true)" not in code
    # Prior PCD is now in map coordinates: loading it must not query a live sensor pose.
    loader = code.split('void SmallGicpRelocalizationNode::loadGlobalMap', 1)[1].split(
        'void SmallGicpRelocalizationNode::registeredPcdCallback', 1)[0]
    assert 'lookupTransform' not in loader


def test_localization_launch_passes_gicp_quality_gates():
    # Evaluate actual launch parameters; defaults now come from project config, not literals.
    context = LaunchContext()
    entities = _load_localization_module().generate_launch_description().entities
    node = _nodes_by_executable(entities, "small_gicp_relocalization_node", context)[0]
    parameters = evaluate_parameters(context, node._Node__parameters)[0]
    expected = dict(max_correction_translation=1.0, max_correction_rotation=0.5,
                    registration_timeout=3.0, registration_rate_hz=2.0,
                    transform_publish_rate_hz=20.0, max_iterations=10, num_neighbors=10)
    for key, value in expected.items():
        assert parameters[key] == value and type(parameters[key]) is type(value)


def test_point_lio_fork_does_not_index_into_reserved_only_vectors():
    # laserMapping.cpp 的 crossmat_list / pbody_list 是 Estimator.cpp 里的全局
    # std::vector，全仓从不 resize。上游此处只 reserve() 就用 operator[] 写入，
    # 而 reserve 只改容量不改 size()，属于标准越界 UB（Release 下表现为偶发崩溃或
    # 静默内存破坏）。同段的 normvec / feats_down_world / Nearest_Points 用的都是
    # resize()，说明是笔误。本仓 2026-07-26 fork 已改为 resize()。
    path = Path(__file__).parents[2] / "point_lio" / "src" / "laserMapping.cpp"
    assert path.is_file(), "point_lio 必须是本仓真源码 fork（见 MANIFEST.md）"
    code = "\n".join(
        line for line in path.read_text(encoding="utf-8").splitlines()
        if not line.lstrip().startswith("//")
    )

    assert "crossmat_list.resize(" in code
    assert "pbody_list.resize(" in code
    assert "crossmat_list.reserve(" not in code
    assert "pbody_list.reserve(" not in code


def test_use_sim_time_is_declared_and_reaches_every_node():
    """`use_sim_time` 必须声明，并传到本 launch 的**每一个**节点。

    2026-08-05 前本 launch 完全没有这个参数，而 sentry_simulation 的 simulation_bringup
    一直在传 `use_sim_time: "true"` —— ROS 2 launch 对未声明的参数**静默忽略**，等于没传。

    后果：pose_adapter 的 use_sim_time 保持 False，用 wall time 判断 sim time 戳消息的
    新鲜度（差 17 亿秒），于是永远误报 `lio odom timeout`、/localization/status 恒
    degraded。实测数据其实正常（/aft_mapped_to_init 59 Hz、/odom 91 Hz）。

    TF 内容不受影响（红线 7：派生数据继承输入戳），只有 health 判定错 —— 而这个缺陷
    长期无人察觉，正是因为四路 health/status 全仓零订阅者。

    这条测试同时锁住"每个节点都要收到"：漏掉任何一个，那个节点就会用错时钟。
    """
    module = _load_localization_module()
    launch_description = module.generate_launch_description()
    context = LaunchContext()

    assert "use_sim_time" in _declare_launch_argument_names(launch_description), (
        "localization.launch.py 必须声明 use_sim_time，否则上层传入会被静默忽略"
    )

    for entity in launch_description.entities:
        if isinstance(entity, DeclareLaunchArgument):
            entity.execute(context)

    # 四个节点：Point-LIO、pose_adapter、small_gicp、lio_only 的静态 TF publisher。
    # Point-LIO 的参数主体来自 yaml，dict 追加在其后（同名后者生效）。
    for executable in (
        "pointlio_mapping",
        "pose_adapter_node",
        "small_gicp_relocalization_node",
        "static_transform_publisher",
    ):
        nodes = _nodes_by_executable(launch_description.entities, executable)
        assert nodes, f"找不到节点 {executable}"
        for node in nodes:
            value = _node_parameter(node, context, "use_sim_time")
            assert value == "false", (
                f"{executable} 的 use_sim_time 应随 launch 参数（默认 false），实为 {value}"
            )


def test_acc_norm_matches_each_profiles_imu_acceleration_unit():
    """`acc_norm` 必须与该 profile 的 IMU 加速度单位一致，两个 profile 的值本就不同。

    Point-LIO 内部一律做 `acc * G_m_s2 / acc_norm`（`laserMapping.cpp` 与
    `Estimator.cpp` 共四处），所以 `acc_norm` 的语义是"输入加速度的重力模长"：

    - 实车 Livox 内置 IMU 输出以 g 为单位（模长 1）=> `acc_norm: 1.0`
    - 仿真 Ignition IMU 输出 m/s²（实测静止模长恒为 9.8100）=> `acc_norm: 9.81`

    2026-08-08 前仿真 profile 错用 1.0，加速度进滤波器时被放大 9.81 倍。症状极具
    误导性：**零云台角下位移尺度几乎正确**（实测 0.598 m vs 真值 0.600 m），只有非零
    云台角才暴露——五次实测分别是真值的 1.59 / 2.58 / 43.94 / 23.56 / 22.60 倍，方向
    却一直准（误差 < 1°）。改成 9.81 后三次复现 0.998 / 0.993 / 0.999。

    这条测试存在的理由是它**不需要跑 Gazebo**：运行时判据
    `verify_gimbal_decoupling` 也锁了尺度，但那要起全链且只在非零云台下才失败。
    """
    root = Path(__file__).parents[3]
    expected = {
        'config/localization/point_lio_mid360.yaml': 1.0,
        'src/sentry_localization/config/point_lio_mid360_simulation.yaml': 9.81,
    }
    for name, want in expected.items():
        path = root / name
        assert path.exists(), f"缺少 profile {name}"
        loaded = yaml.safe_load(path.read_text(encoding="utf-8"))
        # Point-LIO 的 yaml 是 <node_name>/ros__parameters 结构，逐层找 mapping.acc_norm。
        found = []

        def walk(node):
            if isinstance(node, dict):
                if "acc_norm" in node:
                    found.append(node["acc_norm"])
                for value in node.values():
                    walk(value)

        walk(loaded)
        assert len(found) == 1, f"{name} 里应恰好有一个 acc_norm，实为 {found}"
        assert found[0] == want, (
            f"{name} 的 acc_norm 应为 {want}（IMU 单位决定），实为 {found[0]}。"
            "Point-LIO 做 acc * G_m_s2 / acc_norm，配错会整体缩放加速度"
        )
