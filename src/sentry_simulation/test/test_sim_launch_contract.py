"""仿真 launch 与桥接配置的契约检查。

重点是"仿真与实车共用同一套定位/导航配置"这条原则：话题名一致、frame 名一致，
差异只允许出现在 use_sim_time 和 profile 选择上。任何在仿真里另开分支的接线都会
让仿真结论失去迁移价值。
"""

import ast
from pathlib import Path
import runpy
import xml.etree.ElementTree as ET

import pytest
import yaml


def _pkg_dir() -> Path:
    return Path(__file__).parents[1]


@pytest.fixture(scope="module")
def bridge_config() -> list:
    path = _pkg_dir().parents[1] / 'config/communication/simulation/ros_gz_bridge.yaml'
    return yaml.safe_load(path.read_text(encoding="utf-8"))


@pytest.fixture(scope="module")
def launch_source() -> str:
    return (_pkg_dir() / "launch" / "gazebo.launch.py").read_text(encoding="utf-8")


def _by_ros_topic(config: list) -> dict:
    return {entry["ros_topic_name"]: entry for entry in config}


def test_bridge_publishes_the_same_imu_topic_the_real_vehicle_uses(bridge_config):
    # 实车 livox 驱动发 /livox/imu，由 sentry_sensor_pipeline 规范化。仿真必须同名，
    # 否则要为仿真单开一份 pipeline 配置。
    topics = _by_ros_topic(bridge_config)
    assert "/livox/imu" in topics
    assert topics["/livox/imu"]["ros_type_name"] == "sensor_msgs/msg/Imu"


def test_bridged_cloud_goes_through_the_adapter_before_the_real_topic_name(bridge_config):
    # Ignition 点云缺 per-point `time` 字段、且用 ±inf 表示无回波，不能直接当实车话题
    # 用（Point-LIO 的 VELO16 分支会退化到按 yaw 反推时间的错误路径）。
    # 桥出 _raw，由 sim_cloud_adapter 补齐后再以实车话题名发出。
    topics = _by_ros_topic(bridge_config)
    assert "/livox/lidar/pointcloud_raw" in topics
    assert topics["/livox/lidar/pointcloud_raw"]["ros_type_name"] == "sensor_msgs/msg/PointCloud2"
    # 桥本身不得直接占用实车话题名，否则会与 adapter 的输出冲突。
    assert "/livox/lidar/pointcloud" not in topics

    launch = (_pkg_dir() / "launch" / "gazebo.launch.py").read_text(encoding="utf-8")
    assert '"input_topic": "/livox/lidar/pointcloud_raw"' in launch
    assert '"output_topic": "/livox/lidar/pointcloud"' in launch


def test_bridge_provides_a_simulation_clock(bridge_config):
    # 所有节点将以 use_sim_time:=true 运行，没有 /clock 会全部停在等待时间。
    topics = _by_ros_topic(bridge_config)
    assert "/clock" in topics
    assert topics["/clock"]["ros_type_name"] == "rosgraph_msgs/msg/Clock"


def test_ground_truth_odometry_is_not_wired_into_the_navigation_chain(bridge_config):
    # 真值 odom 只能用于对照。若它占用 /odom，导航链就绕过了 Point-LIO ->
    # pose_adapter 这条被验证对象，仿真变成自证。
    topics = _by_ros_topic(bridge_config)
    assert "/odom" not in topics
    assert "/sim/odometry_gt" in topics


def test_imu_link_truth_is_isolated_from_the_navigation_chain(bridge_config):
    topics = _by_ros_topic(bridge_config)
    assert "/sim/imu_link_gt" in topics
    entry = topics["/sim/imu_link_gt"]
    assert entry["gz_topic_name"] == "/sim/imu_link_gt"
    assert entry["ros_type_name"] == "nav_msgs/msg/Odometry"
    assert entry["direction"] == "GZ_TO_ROS"
    assert entry["lazy"] is True


def test_gz_sensor_paths_match_the_model_link_names(bridge_config):
    # Ignition 话题路径按 world/model/link/sensor 拼，link 名写错则话题不存在，
    # 现象是"仿真在跑但一直没有点云"，很难定位。
    topics = _by_ros_topic(bridge_config)
    lidar = topics["/livox/lidar/pointcloud_raw"]["gz_topic_name"]
    imu = topics["/livox/imu"]["gz_topic_name"]
    assert lidar == (
        "/world/default/model/sentry/link/mid360/sensor/mid360_lidar/scan/points"
    ), lidar
    assert imu == (
        "/world/default/model/sentry/link/mid360_imu/sensor/mid360_imu/imu"
    ), imu


def test_launch_defaults_to_headless(launch_source):
    # 沙盒与 CI 无法渲染 GUI；默认必须无头，否则自动化验证直接失败。
    assert '"headless",\n                default_value="true"' in launch_source


def test_launch_fails_fast_on_a_missing_world(launch_source):
    # 世界名写错时 ign gazebo 会起一个空世界并静默运行，现象是"节点都在但没有点云"。
    assert "仿真世界不存在" in launch_source
    assert "os.path.isfile(world_path)" in launch_source


def test_launch_does_not_start_localization_or_navigation(launch_source):
    # 仿真只提供传感器数据，定位与导航必须复用实车 launch。
    for forbidden in ("localization.launch.py", "sisyphus_bringup", "point_lio"):
        assert forbidden not in launch_source, forbidden


MODEL_DIRS = ("sentry", "sentry_inverted")


def _model_sdf(model_dir: str) -> str:
    return (_pkg_dir() / "models" / model_dir / "model.sdf").read_text(encoding="utf-8")


@pytest.mark.parametrize("model_dir", MODEL_DIRS)
def test_sensors_override_ignition_frame_ids_to_the_real_frame_names(model_dir):
    # 两个 preset 都必须保持同一传感器 frame/topic 契约；不能只锁 legacy 副本。
    sdf = _model_sdf(model_dir)
    assert "<ignition_frame_id>mid360_frame</ignition_frame_id>" in sdf
    assert "<ignition_frame_id>livox_frame</ignition_frame_id>" in sdf


@pytest.mark.parametrize("model_dir", MODEL_DIRS)
def test_sensors_do_not_pin_explicit_gz_topics(model_dir):
    # 显式 <topic> 会覆盖 Ignition 默认的世界作用域路径，而 ros_gz_bridge.yaml 正是按
    # 那个路径拼的。实测踩过：写了 <topic> 后传感器发到 /mid360/points，桥接静默不工作。
    sdf = _model_sdf(model_dir)
    assert "<topic>mid360/points</topic>" not in sdf
    assert "<topic>mid360/imu</topic>" not in sdf


@pytest.mark.parametrize("model_dir", MODEL_DIRS)
def test_imu_truth_uses_the_sensor_link_and_matches_its_rate(model_dir):
    sdf = _model_sdf(model_dir)
    assert "sentry_simulation::LinkKinematicsPublisher" in sdf
    assert "<link_name>mid360_imu</link_name>" in sdf
    assert "<topic>/sim/imu_link_gt</topic>" in sdf
    assert "<update_rate>1000.0</update_rate>" in sdf


def test_gazebo_launch_exports_the_in_repo_plugin_path(launch_source):
    assert "IGN_GAZEBO_SYSTEM_PLUGIN_PATH" in launch_source
    assert 'get_package_prefix("sentry_simulation")' in launch_source


def _plugin_names(sdf: str) -> list[str]:
    root = ET.fromstring(sdf)
    return [plugin.attrib["name"] for plugin in root.findall(".//plugin")]


@pytest.mark.parametrize("model_dir", MODEL_DIRS)
def test_drive_profile_switch_replaces_exactly_one_actuator_plugin(model_dir):
    model_path = _pkg_dir() / "models" / model_dir / "model.sdf"
    model_sdf = model_path.read_text(encoding="utf-8")
    begin_marker = "<!-- DRIVE_PLUGIN_BEGIN -->"
    end_marker = "<!-- DRIVE_PLUGIN_END -->"
    assert model_sdf.count(begin_marker) == 1
    assert model_sdf.count(end_marker) == 1

    default_plugins = _plugin_names(model_sdf)
    assert default_plugins.count("ignition::gazebo::systems::VelocityControl") == 1
    assert "sentry_simulation::PlanarForceControl" not in default_plugins

    launch_namespace = runpy.run_path(str(_pkg_dir() / "launch" / "gazebo.launch.py"))
    from ament_index_python.packages import get_package_share_directory
    force_sdf = launch_namespace["_force_profile_model_xml"](
        str(model_path), get_package_share_directory('sentry_simulation')
    )
    force_plugins = _plugin_names(force_sdf)
    assert "ignition::gazebo::systems::VelocityControl" not in force_plugins
    assert force_plugins.count("sentry_simulation::PlanarForceControl") == 1
    assert force_plugins.count("sentry_simulation::LinkKinematicsPublisher") == 1

    # 两个标记外逐字不变；防止 profile 切换顺手改掉传感器/外参。
    model_begin = model_sdf.index(begin_marker) + len(begin_marker)
    force_begin = force_sdf.index(begin_marker) + len(begin_marker)
    model_end = model_sdf.index(end_marker)
    force_end = force_sdf.index(end_marker)
    assert force_sdf[:force_begin] == model_sdf[:model_begin]
    assert force_sdf[force_end:] == model_sdf[model_end:]


def test_inverted_model_keeps_all_plugins_and_sensor_contracts_identical_to_legacy():
    """双 SDF 允许安装 pose 不同，但传感器/执行器/真值插件必须完全同源。

    这是复制模型的长期漂移门：以后 legacy 增删 frame_id、IMU truth、drive/gimbal
    插件或参数，而忘记同步 inverted 时，测试立即变红。
    """
    roots = {
        model_dir: ET.fromstring(_model_sdf(model_dir)) for model_dir in MODEL_DIRS
    }

    def canonical_elements(root, xpath):
        return sorted(ET.tostring(element, encoding="unicode") for element in root.findall(xpath))

    legacy = roots["sentry"]
    inverted = roots["sentry_inverted"]
    assert canonical_elements(legacy, ".//sensor") == canonical_elements(inverted, ".//sensor")
    assert canonical_elements(legacy, ".//plugin") == canonical_elements(inverted, ".//plugin")

    # drive profile 文本替换依赖这两个标记；XML 解析会丢注释，单独锁数量。
    for model_dir in MODEL_DIRS:
        sdf = _model_sdf(model_dir)
        assert sdf.count("<!-- DRIVE_PLUGIN_BEGIN -->") == 1, model_dir
        assert sdf.count("<!-- DRIVE_PLUGIN_END -->") == 1, model_dir


def test_force_profile_keeps_the_chassis_topic_and_finite_positive_limits():
    fragment = ET.fromstring(
        (_pkg_dir().parents[1] / 'config/control/simulation/force_control_plugin.sdf').read_text(
            encoding="utf-8"
        )
    )
    assert fragment.attrib["name"] == "sentry_simulation::PlanarForceControl"
    assert fragment.findtext("topic") == "/model/sentry/cmd_vel"
    for field in (
        "kp_x",
        "kp_y",
        "kp_yaw",
        "max_force_x",
        "max_force_y",
        "max_torque_yaw",
    ):
        assert float(fragment.findtext(field)) > 0.0, field


def test_gazebo_defaults_to_force_and_rejects_unknown_drive_profiles(launch_source):
    assert '"drive_profile",\n                default_value="force"' in launch_source
    assert 'drive_profile not in ("velocity", "force")' in launch_source
    assert "_force_profile_model_xml(model_path, pkg_share, context.launch_configurations.get('frozen_drive'))" in launch_source
    assert '_body_profile_model_xml(model_xml, body_profile, profile_path)' in launch_source


def test_gazebo_maps_only_current_lidar_mount_presets_to_models():
    namespace = runpy.run_path(str(_pkg_dir() / "launch" / "gazebo.launch.py"))
    model_dir_for = namespace["_model_dir_for_lidar_mount"]

    assert model_dir_for("legacy") == "sentry"
    assert model_dir_for("inverted_520") == "sentry_inverted"
    for invalid in ("inverted_580", "unknown", ""):
        with pytest.raises(RuntimeError, match="lidar_mount 只能是"):
            model_dir_for(invalid)


def _launch_default(filename, name):
    from launch import LaunchContext
    from launch.actions import DeclareLaunchArgument
    from launch.utilities import perform_substitutions
    namespace = runpy.run_path(str(_pkg_dir() / 'launch' / filename))
    description = namespace['generate_launch_description']()
    declaration = next(action for action in description.entities
                       if isinstance(action, DeclareLaunchArgument) and action.name == name)
    return perform_substitutions(LaunchContext(), declaration.default_value)


def test_synthetic_point_time_span_is_explicit_and_rejects_invalid_values(launch_source):
    assert _launch_default('gazebo.launch.py', 'sim_point_time_span_s') == '0.000001'
    assert "default_value=RuntimeSetting('point_time_span_s')" in launch_source
    namespace = runpy.run_path(str(_pkg_dir() / "launch" / "gazebo.launch.py"))
    parse = namespace["_parse_point_time_span_s"]
    assert parse("0.1") == pytest.approx(0.1)
    assert parse("0.000001") == pytest.approx(0.000001)
    for invalid in ("0", "-0.1", "nan", "inf", "not-a-number"):
        with pytest.raises(RuntimeError):
            parse(invalid)


def test_planned_gazebo_arguments_do_not_reopen_factory_defaults():
    from launch import LaunchContext
    from launch.actions import DeclareLaunchArgument
    namespace = runpy.run_path(str(_pkg_dir() / 'launch/gazebo.launch.py'))
    generate = namespace['generate_launch_description']

    def forbidden_read(*args):
        raise AssertionError('Explicit frozen arguments must not read default data')

    generate.__globals__['simulation_runtime'] = forbidden_read
    description = generate()
    context = LaunchContext()
    context.launch_configurations.update(sim_point_time_span_s='0.000001', x_pose='0.0',
                                         y_pose='0.0', z_pose='0.05', yaw='0.0')
    for action in description.entities:
        if isinstance(action, DeclareLaunchArgument) and action.name in context.launch_configurations:
            action.execute(context)


def test_adapter_uses_the_same_epsilon_default():
    source = (_pkg_dir() / "sentry_simulation" / "sim_cloud_adapter.py").read_text(
        encoding="utf-8"
    )
    assert "DEFAULT_POINT_TIME_SPAN_S = 0.000001" in source
    assert 'self.declare_parameter("point_time_span_s", DEFAULT_POINT_TIME_SPAN_S)' in source


def _bringup_source() -> str:
    return (_pkg_dir() / "launch" / "simulation_bringup.launch.py").read_text(
        encoding="utf-8"
    )


def _motion_probe_source() -> str:
    return (_pkg_dir() / "launch" / "motion_probe_bringup.launch.py").read_text(
        encoding="utf-8"
    )


def _imu_consistency_bringup_source() -> str:
    return (
        _pkg_dir() / "launch" / "imu_consistency_bringup.launch.py"
    ).read_text(encoding="utf-8")


def _gimbal_probe_source() -> str:
    return (_pkg_dir() / "launch" / "gimbal_probe_bringup.launch.py").read_text(
        encoding="utf-8"
    )


def test_motion_probe_bypasses_nav2_and_cmd_vel_adapter():
    source = _motion_probe_source()
    assert "gazebo.launch.py" in source
    assert "localization.launch.py" in source
    assert "sim_chassis_executor" in source
    assert "sisyphus_bringup.launch.py" not in source
    assert "cmd_vel_adapter.launch.py" not in source


def test_motion_probe_keeps_the_same_tf_ownership_and_sim_time_contract():
    source = _motion_probe_source()
    assert "robot_state_publisher.launch.py" in source
    assert '"localization_mode": "lio_only"' in source
    assert '"use_sim_time": "true"' in source
    assert '"use_sim_time": True' in source


def test_imu_consistency_bringup_is_independent_of_point_lio_and_nav2():
    source = _imu_consistency_bringup_source()
    assert "gazebo.launch.py" in source
    assert "mid360_pipeline.launch.py" in source
    assert "sim_chassis_executor" in source
    for forbidden in (
        "localization.launch.py",
        "point_lio",
        "sisyphus_bringup.launch.py",
        "cmd_vel_adapter.launch.py",
    ):
        assert forbidden not in source


def test_imu_consistency_bringup_uses_sim_time_and_the_real_sensor_contract():
    source = _imu_consistency_bringup_source()
    assert '"use_sim_time": "true"' in source
    assert '"use_sim_time": True' in source
    assert '"/cmd_vel_sim"' in source
    assert '"/sim/joint_states"' in source


def test_every_gazebo_bringup_forwards_drive_profile_and_point_time_span():
    for name, source in (
        ("simulation", _bringup_source()),
        ("motion", _motion_probe_source()),
        ("gimbal", _gimbal_probe_source()),
        ("imu_consistency", _imu_consistency_bringup_source()),
    ):
        assert 'DeclareLaunchArgument("drive_profile", default_value="force")' in source, name
        forwards_inline = '"drive_profile": LaunchConfiguration("drive_profile")' in source
        forwards_variable = (
            'drive_profile = LaunchConfiguration("drive_profile")' in source
            and '"drive_profile": drive_profile' in source
        )
        assert forwards_inline or forwards_variable, name
        filename = {'simulation': 'simulation_bringup.launch.py',
                    'motion': 'motion_probe_bringup.launch.py',
                    'gimbal': 'gimbal_probe_bringup.launch.py',
                    'imu_consistency': 'imu_consistency_bringup.launch.py'}[name]
        assert _launch_default(filename, 'sim_point_time_span_s') == '0.000001', name
        forwards_point_time_inline = (
            '"sim_point_time_span_s": LaunchConfiguration("sim_point_time_span_s")' in source
        )
        forwards_point_time_variable = (
            'point_time_span_s = LaunchConfiguration("sim_point_time_span_s")' in source
            and '"sim_point_time_span_s": point_time_span_s' in source
        )
        assert forwards_point_time_inline or forwards_point_time_variable, name
        assert '"lidar_mount"' in source, name
        assert '"lidar_mount": LaunchConfiguration("lidar_mount")' in source or (
            'lidar_mount = LaunchConfiguration("lidar_mount")' in source
            and '"lidar_mount": lidar_mount' in source
        ), name


def test_normal_gimbal_verifier_cleanup_uses_a_slow_ramp_not_a_target_step():
    source = (_pkg_dir() / "test" / "verify_gimbal_decoupling.py").read_text(
        encoding="utf-8"
    )
    finally_block = source.split("    finally:", maxsplit=1)[1]
    assert "verifier.stop_chassis_and_return_gimbal_slowly()" in finally_block
    assert "yaw=0.0" not in finally_block

    ramp_method = source.split(
        "    def stop_chassis_and_return_gimbal_slowly", maxsplit=1
    )[1].split("    def wait_ready", maxsplit=1)[0]
    assert "GIMBAL_RETURN_RATE_RAD_S" in ramp_method
    assert "math.ceil(abs(start_yaw) / max_step)" in ramp_method
    assert "target = start_yaw * (1.0 - index / ramp_steps)" in ramp_method
    assert "cmd=(0.0, 0.0)" in ramp_method


def test_navigation_disables_the_legacy_odom_bridge():
    block = _navigation_include_block()
    assert '"start_odom_bridge": "false"' in block


def test_bringup_closes_the_control_loop():
    # 曾经的缺陷：README 声明 cmd_vel_adapter 输出重映射到 /cmd_vel_sim，但 bringup
    # 根本没启动 cmd_vel_adapter。结果是 Nav2 的速度停在 /cmd_vel_nav2_result、
    # 车不动、Point-LIO 永远观测到静止，整个"规划→运动→重新观测"的环是断的。
    # 静止下 MPPI 输出、goal checker、避障、TF 外推全都验不到。
    source = _bringup_source()
    assert "cmd_vel_adapter.launch.py" in source
    assert '"output_cmd_vel_topic": "/cmd_vel_sim"' in source


def test_bringup_reuses_the_real_vehicle_cmd_vel_adapter():
    # 必须复用实车节点（同一套 TF 查询与失效语义），不能为仿真另写一个转发器——
    # 否则 cmd_vel_adapter 的旋转方向/失效行为在仿真里得不到验证。
    source = _bringup_source()
    assert "sentry_frame_adapter" in source
    # 不允许出现仿真专属的速度转发实现。
    assert "cmd_vel_sim_publisher" not in source


def _scheduled_delay(action_name):
    """Inspect actual TimerAction arguments; keep the AST association to each role.

    Constructing the launch description does not execute it or initialize ROS.
    This checks settings loaded by the real launch, not a duplicated literal table.
    """
    namespace = runpy.run_path(str(_pkg_dir() / 'launch/simulation_bringup.launch.py'))
    generate = namespace['generate_launch_description']
    original = generate.__globals__['TimerAction']
    periods = []

    def record_timer(*args, **kwargs):
        periods.append(float(kwargs['period']))
        return original(*args, **kwargs)

    generate.__globals__['TimerAction'] = record_timer
    try:
        generate()
    finally:
        generate.__globals__['TimerAction'] = original
    timers = sorted((node for node in ast.walk(ast.parse(_bringup_source()))
                     if isinstance(node, ast.Call) and isinstance(node.func, ast.Name)
                     and node.func.id == 'TimerAction'), key=lambda node: node.lineno)
    assert len(timers) == len(periods)
    delays = []
    for node, period in zip(timers, periods):
        actions = next(keyword.value for keyword in node.keywords if keyword.arg == 'actions')
        if isinstance(actions, ast.List) and any(
                isinstance(action, ast.Name) and action.id == action_name for action in actions.elts):
            delays.append(period)
    assert len(delays) == 1, f"Expected one startup timer for {action_name}: {delays}"
    return delays[0]


def test_cmd_vel_adapter_starts_after_pose_adapter_publishes_tf():
    # cmd_vel_adapter 依赖 fake_yaw_base->big_yaw_link（由 pose_adapter 发）。
    # 早于定位启动会让它持续输出零速并刷 tf_unavailable。
    localization_at = _scheduled_delay("localization")
    adapter_at = _scheduled_delay("cmd_vel_adapter")
    navigation_at = _scheduled_delay("navigation")
    assert localization_at < adapter_at < navigation_at


@pytest.mark.parametrize("model_dir", MODEL_DIRS)
def test_gimbal_joint_is_driven_and_speed_is_reframed(model_dir):
    """云台关节可转动的三个前提必须**同时**成立，缺一不可。

    2026-08-05 前 chassis_to_big_yaw 是 fixed，因为：revolute 而无驱动 => 云台成自由摆
    （实测转到 0.99 rad）=> 假 yaw 注入 TF(fake_yaw_base <- big_yaw_link) => cmd_vel_adapter
    照假 yaw 旋转速度 => 车原地打转（实测 path 累计 114 m 而净位移仅 0.16 m）。

    现在允许 revolute，前提是驱动与第二级旋转都到位。少任何一件都必须退回 fixed。
    """
    sdf = _model_sdf(model_dir)

    # 前提 1：关节可转
    assert '<joint name="chassis_to_big_yaw" type="revolute">' in sdf

    # 前提 2：有位置控制器驱动它，无指令时保持零位（不退化成自由摆的保证）。
    # 注意匹配 systems::JointPositionController —— SDF 里另有 JointStatePublisher
    # （只读关节状态、不驱动），名字含同一子串，只查 "Joint" 会误判。
    assert "systems::JointPositionController" in sdf
    assert "<joint_name>chassis_to_big_yaw</joint_name>" in sdf

    # 前提 3：launch 起了 sim_chassis_executor 做 big_yaw_link -> chassis 的第二级旋转。
    # 没有它，VelocityControl 会把 big_yaw_link 系速度当底盘系执行，云台一转车就走偏。
    source = _bringup_source()
    assert "sim_chassis_executor" in source
    assert "big_yaw_link" in sdf and "chassis" in sdf


def test_chassis_command_goes_through_the_executor(bridge_config):
    """桥到 Gazebo 的必须是 executor 的输出（chassis 系），不能是 adapter 的输出。

    cmd_vel_adapter 输出 big_yaw_link 系速度；VelocityControl 按 model 局部系
    （= 底盘系）解释。中间必须经 sim_chassis_executor 做第二级旋转。直接把
    /cmd_vel_sim 桥过去 => 跳过第二级 => 云台非零角时车走偏而不是走直。
    """
    topics = _by_ros_topic(bridge_config)
    assert "/cmd_vel_chassis_sim" in topics
    entry = topics["/cmd_vel_chassis_sim"]
    assert entry["gz_topic_name"] == "/model/sentry/cmd_vel", entry["gz_topic_name"]
    assert entry["direction"] == "ROS_TO_GZ"

    # adapter 的输出不得直接进 gz —— 锁住"不能绕过 executor"
    assert "/cmd_vel_sim" not in topics


def test_every_ground_truth_consumer_guards_freshness():
    """凡是订阅 `/sim/odometry_gt` 的判据，都必须过 `GroundTruthGuard`。

    2026-08-08 实测：该话题的 ros_gz_bridge **会中途断开**，而它是 `transient_local` ——
    订阅端此后仍能读到**最后一条缓存**，不报错、不抛异常。排查时两次采样相隔 19 分钟、
    真值逐位相同才发现。

    这类失效**让判据静默通过**，比失败危险得多。最典型的是 verify_safety_gate 阶段 2：
    它断言"真值位移 = 0"，而陈旧缓存天然满足这条，等于把最关键的断言变成恒真装饰。

    所以这条测试锁的是"新增判据不许绕过守卫"，而不是某一条判据的具体行为。
    """
    test_dir = _pkg_dir() / "test"
    offenders = []
    for path in sorted(test_dir.glob("verify_*.py")):
        source = path.read_text(encoding="utf-8")
        if "/sim/odometry_gt" not in source:
            continue
        if "GroundTruthGuard" not in source:
            offenders.append(path.name)
    assert not offenders, (
        f"以下判据订阅了 /sim/odometry_gt 但没有接 GroundTruthGuard：{offenders}。"
        "bridge 断开后它们会静默使用 transient_local 陈旧缓存。"
    )


def test_safety_gate_sits_between_the_adapter_and_the_executor():
    """速度必须**穿过** safety gate 才能到执行器，不能绕过它。

    门放在 cmd_vel_adapter 之后是刻意的：adapter 是 /cmd_spin 的汇入点，门若放在它之前，
    自旋注入的 angular.z 会绕过门。而 executor 若仍订阅 adapter 的 /cmd_vel_sim，
    门就形同虚设——它照样发布状态、照样输出零速，但没人听。
    """
    source = _bringup_source()
    assert "safety_gate.launch.py" in source
    assert '"input_cmd_vel_topic": "/cmd_vel_sim"' in source
    assert '"output_cmd_vel_topic": "/cmd_vel_safe_sim"' in source

    # executor 必须消费门的输出，而不是 adapter 的输出。
    executor_block = source[source.index('executable="sim_chassis_executor"'):]
    assert '"input_topic": LaunchConfiguration("executor_input_topic")' in executor_block
    assert '"executor_input_topic", default_value="/cmd_vel_safe_sim"' in source


def test_safety_gate_does_not_require_the_bridge_in_simulation():
    """仿真链没有 sentry_bridge，要求它会让门永久拒绝、车永远不动。

    这条把"为什么仿真不要求 bridge"钉成判据，避免后来人为了"更严格"把它打开，
    然后花时间查一个不存在的故障。
    """
    source = _bringup_source()
    gate_at = source.index("safety_gate.launch.py")
    gate_block = source[gate_at : source.index("chassis_executor = Node")]
    assert '"require_bridge_status": "true"' not in gate_block


def test_gazebo_joint_states_never_reach_the_robot_state_publisher(bridge_config):
    """红线保护：Gazebo 关节状态必须带 /sim 前缀，不能桥到 /joint_states。

    URDF 里 big_yaw_joint 是 continuous。一旦云台关节出现在 /joint_states 上，
    robot_state_publisher 就会发布 fake_yaw_base -> big_yaw_link，与 pose_adapter
    形成双 TF owner，直接违反红线 3/4。症状是 TF 抖动、时好时坏，极难定位。
    """
    topics = _by_ros_topic(bridge_config)
    assert "/sim/joint_states" in topics
    assert "/joint_states" not in topics


def test_robot_state_publisher_starts_before_the_tf_consumers():
    # RSP 发布 URDF 静态 TF（含 big_yaw_link）。pose_adapter 与 cmd_vel_adapter 都要查
    # 这条链。原先 RSP 跟在 sisyphus_bringup 里（t=16 s）比两个 adapter 晚，导致它们卡在
    # "big_yaw_link does not exist"，cmd_vel_adapter 按失效语义持续输出零速——实测
    # 501 条消息全为 0，Nav2 因此永远 Failed to make progress。
    source = _bringup_source()
    rsp_at = _scheduled_delay("robot_state_publisher")
    loc_at = _scheduled_delay("localization")
    adapter_at = _scheduled_delay("cmd_vel_adapter")
    assert rsp_at < loc_at < adapter_at

    # 不能同时起两份 RSP（会重复发同一批静态 TF）。
    assert '"start_robot_state_publisher": "false"' in source


def _navigation_include_block() -> str:
    """只取 navigation = IncludeLaunchDescription(...) 这一段。

    必须限定范围：整个文件里 "use_sim_time": "true" 出现在四个 include 块中，
    "remote_navigation.rviz" 也出现在 DeclareLaunchArgument 的默认值里。
    在全文上做 `in source` 断言会恒真——那是装饰判据，不是判据。
    """
    source = _bringup_source()
    start = source.index("navigation = IncludeLaunchDescription(")
    end = source.index("return LaunchDescription(", start)
    return source[start:end]


def test_bringup_passes_an_explicit_rviz_config():
    # 曾经的缺陷：bringup 只透传 use_rviz、不透传 rviz_config。
    # sisyphus_bringup 在 rviz_config 为空时会去找
    # nav2_bringup/rviz/nav2_default_view.rviz，而本机并未安装 nav2_bringup
    # （`ros2 pkg prefix nav2_bringup` → Package not found）。它的 except 分支
    # 返回空字符串，RViz 于是以 `arguments=[]` 启动——开出来是一个只有 Grid 的
    # 空白窗口：没有 TF、没有机器人模型、没有 costmap、没有 /plan。
    #
    # 现象极具误导性：进程起来了、日志无报错、话题也都在发，只是 RViz 里什么都没有，
    # 很容易被当成"仿真没跑起来"而去查 Gazebo 或定位链。
    block = _navigation_include_block()
    assert '"rviz_config"' in block, (
        "simulation_bringup 必须在 navigation 的 launch_arguments 里显式透传"
        " rviz_config；只声明 DeclareLaunchArgument 而不传下去等于没传，"
        " sisyphus_bringup 会 fallback 到未安装的 nav2_bringup，退化成空白 RViz。"
    )


def test_bringup_rviz_config_defaults_to_the_in_repo_view():
    """默认必须指向本仓自己的配置（Fixed Frame=map，含 TF/机器人/地图/costmap/plan）。

    断言的是 PathJoinSubstitution 里的**路径片段**，不是文件里出现过这个文件名——
    description 文本里也写着 remote_navigation.rviz，只做子串查找会恒真。
    """
    source = _bringup_source()
    assert '"rviz", "remote_navigation.rviz"' in source, (
        "rviz_config 的 default_value 必须是 PathJoinSubstitution([...,"
        ' "rviz", "remote_navigation.rviz"])。'
    )


def test_bringup_rviz_runs_on_simulation_time():
    # RViz 必须以 use_sim_time 运行。仿真节点的时间戳是 sim time（从 0 开始），
    # 而 wall time 是 1.7e9 量级；两者相差十几亿秒，RViz 会把所有 TF 判成过期，
    # 机器人和 TF 一律显示不出来。
    #
    # RViz 节点在 sisyphus_bringup 内部以传入的 use_sim_time 作为 parameters 启动，
    # 所以这里断言的是 navigation 块里传下去的那个值。
    block = _navigation_include_block()
    assert '"use_sim_time": "true"' in block


def test_fault_injection_launch_uses_real_nodes_and_isolated_topics():
    source = (_pkg_dir() / "launch" / "fault_injection_bringup.launch.py").read_text(
        encoding="utf-8"
    )

    for executable in (
        "mid360_pipeline_node",
        "pose_adapter_node",
        "cmd_vel_adapter_node",
        "sim_chassis_executor",
    ):
        assert f'executable="{executable}"' in source
    assert '"use_sim_time": True' in source
    assert '"/fault/cmd_vel_nav2_result"' in source
    assert '"/fault/frame_status"' in source
    assert '"cmd_vel_timeout_s": 0.3' in source
    assert '"input_timeout_s": 0.3' in source


def test_gimbal_probe_reuses_motion_chain_and_real_cmd_vel_adapter():
    source = (_pkg_dir() / "launch" / "gimbal_probe_bringup.launch.py").read_text(
        encoding="utf-8"
    )

    assert '"motion_probe_bringup.launch.py"' in source
    assert 'FindPackageShare("sentry_frame_adapter")' in source
    assert '"cmd_vel_adapter.launch.py"' in source
    assert '"output_cmd_vel_topic": "/cmd_vel_sim"' in source
    assert "TimerAction(period=14.0, actions=[cmd_vel_adapter])" in source


def _declared_choices(source: str, name: str) -> tuple:
    """返回 DeclareLaunchArgument(name, default_value=..., choices=[...]) 的 (default, choices)。"""
    for node in ast.walk(ast.parse(source)):
        if (isinstance(node, ast.Call) and getattr(node.func, "id", None) == "DeclareLaunchArgument"
                and node.args and isinstance(node.args[0], ast.Constant)
                and node.args[0].value == name):
            keywords = {keyword.arg: keyword.value for keyword in node.keywords}
            return (ast.literal_eval(keywords["default_value"]),
                    ast.literal_eval(keywords["choices"]))
    raise AssertionError(f"未声明 launch 参数 {name}")


def _include_arguments(source: str, launch_file: str) -> dict:
    """返回 include 某个 launch 文件时 launch_arguments 字典的 {键: 值源码}。"""
    for node in ast.walk(ast.parse(source)):
        if not (isinstance(node, ast.Call)
                and getattr(node.func, "id", None) == "IncludeLaunchDescription"):
            continue
        if launch_file not in ast.unparse(node.args[0]):
            continue
        for keyword in node.keywords:
            if keyword.arg == "launch_arguments":
                mapping = keyword.value.func.value  # {...}.items()
                return {ast.literal_eval(k): ast.unparse(v)
                        for k, v in zip(mapping.keys, mapping.values)}
    raise AssertionError(f"没有 include {launch_file}")


def test_bringup_forwards_mount_and_self_filter_to_localization():
    """仿真自车过滤必须走实车同一套 localization 预设与安装校验。

    此前 simulation_bringup 既不声明 mid360_self_filter，也不把 lidar_mount 传给
    localization：chassis_520/chassis_520_near 在仿真里无从开启，倒置车即使开了也会被
    localization 以 legacy 默认挡下。
    """
    source = _bringup_source()
    arguments = _include_arguments(source, "localization.launch.py")
    assert arguments["lidar_mount"] == "lidar_mount"
    assert arguments["mid360_self_filter"] == "LaunchConfiguration('mid360_self_filter')"

    localization = (
        _pkg_dir().parent / "sentry_localization" / "launch" / "localization.launch.py"
    ).read_text(encoding="utf-8")
    default, choices = _declared_choices(source, "mid360_self_filter")
    assert default == "configured"
    assert choices == _declared_choices(localization, "mid360_self_filter")[1]
