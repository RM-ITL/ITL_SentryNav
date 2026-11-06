"""Entry-scope 语义版本 registry（R6）。

每个 entry 计划在 `scope` 字段记录语义版本（"entry@N"）。校验、解释、比较与
入口策略必须按该版本分派：旧计划永远用其冻结的契约函数解释，新计划用当前
版本编译（sentry_bringup.entry 在导入时把现行实现注册为当前版本）。

冻结纪律：
- 本模块中的 v1_* 是 P4 实施前（2026-10-16）从 sentry_bringup.entry 与
  sentry_bringup.readiness_policy 逐字复制的副本；除明确的契约修订外不得
  改动，也不得对 @1 做“顺手修复”。
- 升级到 @N+1 时：先把当时 @N 的现行实现逐字复制进本模块、把 @N 契约改指
  副本，再修改 entry.py / readiness_policy.py 中的现行实现并注册新版本。
- execution 参数覆盖表、类型/范围与旧 layout 校验已于 2026-10-23 冻结在
  sentry_config.legacy_schema/legacy_execution/legacy_layout；旧版本不能调用活动 schema。
  本地化 native registry 仅在新计划编译时执行，不参与历史 bundle 解释。
"""
import copy
import math
import re
from dataclasses import dataclass, replace
from typing import Callable

from sentry_config.legacy_schema import validate_value

# ---------------------------------------------------------------------------
# 冻结 @1：常量表（2026-10-16 逐字复制自 entry.py / execution_plan.py）
# ---------------------------------------------------------------------------

V1_ENTRIES = (
    "first_trial/navigation",
    "first_trial/mapping",
    "standalone_frame",
    "simulation",
    "production_sim",
)
V1_NAV = ["controller", "planner", "behavior", "bt", "smoother", "waypoint", "navigation_manager"]
V1_TERRAIN = ["loam", "terrain", "terrain_ext"]
V1_BASE = ["description", "sensor", "point_lio", "pose_adapter", "map_to_odom"]
V1_LIFECYCLE = frozenset({
    "/controller_server",
    "/planner_server",
    "/behavior_server",
    "/bt_navigator",
    "/smoother_server",
    "/waypoint_follower",
    "/map_server",
    "/local_costmap/local_costmap",
    "/global_costmap/global_costmap",
    "/slam_toolbox",
})
V1_ROLES = {
    "adapter": ("sentry_frame_adapter", "cmd_vel_adapter_node", "/cmd_vel_adapter"),
    "gate": ("sentry_frame_adapter", "safety_gate_node", "/safety_gate"),
    "bridge": ("sentry_bridge", "sentry_bridge_node", "/sentry_bridge"),
    "description": ("robot_state_publisher", "robot_state_publisher", "/robot_state_publisher"),
    "livox": ("livox_ros_driver2", "livox_ros_driver2_node", "/livox_lidar_publisher"),
    "sensor": ("sentry_sensor_pipeline", "mid360_pipeline_node", "/mid360_pipeline_node"),
    "point_lio": ("point_lio", "pointlio_mapping", "/point_lio"),
    "pose_adapter": ("sentry_localization", "pose_adapter_node", "/pose_adapter"),
    "map_to_odom": ("tf2_ros", "static_transform_publisher", "/lio_only_map_to_odom"),
    "loam": ("loam_interface", "loam_interface_node", "/loam_interface"),
    "terrain": ("terrain_analysis", "terrainAnalysis", "/terrain_analysis"),
    "terrain_ext": ("terrain_analysis_ext", "terrainAnalysisExt", "/terrain_analysis_ext"),
    "map_server": ("nav2_map_server", "map_server", "/map_server"),
    "map_manager": (
        "nav2_lifecycle_manager",
        "lifecycle_manager",
        "/lifecycle_manager_map_server",
    ),
    "controller": ("nav2_controller", "controller_server", "/controller_server"),
    "planner": ("nav2_planner", "planner_server", "/planner_server"),
    "behavior": ("nav2_behaviors", "behavior_server", "/behavior_server"),
    "bt": ("nav2_bt_navigator", "bt_navigator", "/bt_navigator"),
    "smoother": ("nav2_smoother", "smoother_server", "/smoother_server"),
    "waypoint": ("nav2_waypoint_follower", "waypoint_follower", "/waypoint_follower"),
    "navigation_manager": (
        "nav2_lifecycle_manager",
        "lifecycle_manager",
        "/lifecycle_manager_navigation",
    ),
    "projection": (
        "pointcloud_to_laserscan",
        "pointcloud_to_laserscan_node",
        "/mapping_pointcloud_to_laserscan",
    ),
    "scan_gate": ("sentry_sensor_pipeline", "mapping_scan_gate", "/mapping_scan_gate"),
    "slam": ("slam_toolbox", "sync_slam_toolbox_node", "/slam_toolbox"),
    "sim_executor": ("sentry_simulation", "sim_chassis_executor", "/sim_chassis_executor"),
}
V1_EXEC_REMAPS_GATE = [
    ["cmd_vel_in", "/cmd_vel_gated"],
    ["cmd_vel_out", "/cmd_vel"],
    ["sensor_health", "/sensor/mid360/health"],
    ["localization_status", "/localization/status"],
    ["frame_status", "/sentry_frame_adapter/status"],
    ["bridge_status", "/sentry_bridge/status"],
    ["terrain_map", "/terrain_map"],
    ["terrain_map_ext", "/terrain_map_ext"],
]
V1_NAVIGATION_NODES = (
    "controller_server",
    "planner_server",
    "behavior_server",
    "bt_navigator",
    "smoother_server",
    "waypoint_follower",
)
# @1 计划的实现身份模块表：entry_contracts 自身在当时不存在，不能要求旧计划
# 记录它，否则旧 bundle 的 installed 身份核对会以错误理由失败。
V1_MODULES = (
    "sentry_config",
    "sentry_config.core",
    "sentry_config.schema",
    "sentry_config.data",
    "sentry_config.execution",
    "sentry_config.components",
    "sentry_config.navigation",
    "sentry_config.nav2gen",
    "sentry_config.plan",
    "sentry_config.resources",
    "sentry_config.ros_yaml",
    "sentry_config.map_validation",
    "sentry_bringup",
    "sentry_bringup.entry",
    "sentry_bringup.execution_plan",
    "sentry_bringup.readiness_policy",
    "sentry_bringup.health_state_contract",
    "sentry_bringup.entry_runtime",
    "sentry_bringup.attempt",
)

# ---------------------------------------------------------------------------
# 冻结 @1：请求规范化与角色表（逐字复制自 entry.py）
# ---------------------------------------------------------------------------


def v1_normalize_request(request):
    allowed = {
        "entry",
        "world",
        "robot_radius",
        "device",
        "tag_filter",
        "self_filter",
        "map",
        "mount",
        "legacy_validation",
        "tuning_overrides",
    }
    if set(request) - allowed:
        raise ValueError("Unknown request fields: " + str(set(request) - allowed))
    entry = request.get("entry")
    if entry not in V1_ENTRIES:
        raise ValueError("Unsupported entry")
    defaults = dict(
        world="height_gate_test" if entry in ("simulation", "production_sim") else "",
        robot_radius=None,
        device="/dev/gimbal",
        tag_filter="strict",
        self_filter="chassis_520_near",
        map="",
        mount="inverted_520",
        legacy_validation=True,
        tuning_overrides={},
    )
    if entry == "simulation":
        defaults.update(mount="legacy", self_filter="configured", legacy_validation=False)
    if entry == "standalone_frame":
        defaults.update(legacy_validation=False)
    result = dict(defaults, **request)
    if type(result["tuning_overrides"]) is not dict:
        raise ValueError("Invalid tuning overrides")
    for key, value in result["tuning_overrides"].items():
        validate_value(key, value)
    if entry.startswith("first_trial/"):
        if not re.fullmatch(r"trial_[A-Za-z0-9][A-Za-z0-9_-]*", result["world"]):
            raise ValueError("trial_ world required")
        if result["mount"] != "inverted_520" or result["legacy_validation"] is not True:
            raise ValueError("Unsupported first-trial mount/policy")
    radius = result["robot_radius"]
    if entry != "standalone_frame" and (
        type(radius) not in (float, int)
        or isinstance(radius, bool)
        or not math.isfinite(radius)
        or radius <= 0
    ):
        raise ValueError("Explicit finite positive robot_radius required")
    if entry == "production_sim" and radius < math.hypot(0.26, 0.25):
        raise ValueError("Radius does not enclose nominal simulation body")
    if entry in ("simulation", "production_sim") and not re.fullmatch(
        r"[A-Za-z0-9_-]+", result["world"]
    ):
        raise ValueError("Invalid simulation world name")
    if result["tag_filter"] not in ("strict", "legacy", "reject_adhesion") or result[
        "self_filter"
    ] not in ("configured", "off", "chassis_520", "chassis_520_near"):
        raise ValueError("Invalid sensor filter")
    if result["mount"] not in ("legacy", "inverted_520") or (
        result["self_filter"].startswith("chassis_520") and result["mount"] != "inverted_520"
    ):
        raise ValueError("Filter/mount mismatch")
    if (
        not isinstance(result["device"], str)
        or not result["device"].startswith("/dev/")
        or any(c.isspace() for c in result["device"])
    ):
        raise ValueError("Invalid device path")
    if type(result["legacy_validation"]) is not bool:
        raise ValueError("legacy_validation must be boolean")
    return result


def v1_role_set(request):
    entry = request["entry"]
    if entry == "standalone_frame":
        return ["adapter", "gate"]
    if entry == "first_trial/mapping":
        return [
            "description",
            "livox",
            "sensor",
            "point_lio",
            "pose_adapter",
            "map_to_odom",
            *V1_TERRAIN,
            "projection",
            "scan_gate",
            "slam",
        ]
    if entry == "first_trial/navigation":
        return [
            "description",
            "adapter",
            "gate",
            "livox",
            "sensor",
            "point_lio",
            "pose_adapter",
            "map_to_odom",
            "map_server",
            "map_manager",
            *V1_TERRAIN,
            *V1_NAV,
            "bridge",
        ]
    roles = [*V1_BASE, "adapter", "gate", "sim_executor", *V1_TERRAIN, *V1_NAV]
    if entry == "production_sim" or request["map"]:
        roles += ["map_server", "map_manager"]
    if entry == "production_sim":
        roles += ["bridge"]
    return roles


def v1_expected_remaps(role, request):
    sim = request["entry"] in ("simulation", "production_sim")
    if role in ("point_lio", "pose_adapter", "map_to_odom"):
        return [["/tf", "tf"], ["/tf_static", "tf_static"]]
    if role == "adapter":
        return [
            [
                "cmd_vel",
                "/cmd_vel_sim"
                if sim
                else "/cmd_vel_gated"
                if request["entry"] != "standalone_frame"
                else "/cmd_vel",
            ]
        ]
    if role == "gate":
        result = copy.deepcopy(V1_EXEC_REMAPS_GATE)
        result[0][1] = (
            "/cmd_vel_sim"
            if sim
            else "/cmd_vel"
            if request["entry"] == "standalone_frame"
            else "/cmd_vel_gated"
        )
        result[1][1] = (
            "/cmd_vel_safe_sim"
            if sim
            else "/cmd_vel_safe"
            if request["entry"] == "standalone_frame"
            else "/cmd_vel"
        )
        return result
    if role == "bridge" and sim:
        return [
            ["cmd_vel", "/cmd_vel_safe_sim"],
            ["serial/gimbal_joint_state", "/sim/unused_gimbal_feedback"],
        ]
    if role in ("controller", "behavior"):
        return [["cmd_vel", "cmd_vel_nav2_result"]]
    if role == "projection":
        return [["cloud_in", "/terrain_map_ext"], ["scan", "/mapping/scan_raw"]]
    if role == "scan_gate":
        return [["scan_in", "/mapping/scan_raw"], ["scan_out", "/mapping/scan"]]
    return []


# ---------------------------------------------------------------------------
# 冻结 @1：覆盖契约与阶段（逐字复制自 entry.py）
# ---------------------------------------------------------------------------


def v1_inactive_parameters(processes):
    result = {}
    for role, p in processes.items():
        for node, values in p["nodes"].items():
            keys = {}
            if role == "behavior":
                keys.update(
                    {
                        k: "not_declared_nav2_behaviors_1.1.20"
                        for k in (
                            "local_costmap_topic",
                            "global_costmap_topic",
                            "local_footprint_topic",
                            "global_footprint_topic",
                        )
                        if k in values
                    }
                )
            if node in ("/local_costmap/local_costmap", "/global_costmap/global_costmap"):
                keys.update(
                    {
                        k: "not_declared_intensity_obstacle_layer_humble"
                        for k in (
                            "intensity_voxel_layer.tf_filter_tolerance",
                            "intensity_voxel_layer.track_unknown_space",
                        )
                        if k in values
                    }
                )
            if (
                role == "controller"
                and node == "/controller_server"
                and "general_goal_checker" not in values.get("goal_checker_plugins", [])
            ):
                keys.update(
                    {
                        k: "inactive_goal_checker_plugin"
                        for k in values
                        if k.startswith("general_goal_checker.")
                    }
                )
            if keys:
                result[node] = keys
    return result


def v1_default_contracts(processes):
    result = {}
    for p in processes.values():
        for node, values in p["nodes"].items():
            if (
                node in ("/local_costmap/local_costmap", "/global_costmap/global_costmap")
                and "footprint" not in values
            ):
                result[node] = {
                    "footprint": dict(value="[]", package="nav2_costmap_2d", version="1.1.20")
                }
            if node == "/behavior_server":
                result[node] = {
                    name: dict(value=value, package="nav2_behaviors", version="1.1.20")
                    for name, value in (
                        ("costmap_topic", "local_costmap/costmap_raw"),
                        ("footprint_topic", "local_costmap/published_footprint"),
                    )
                    if name not in values
                }
    return result


def v1_stage_of(role, request):
    production = request["entry"] == "production_sim"
    return (
        "navigation"
        if production and role in V1_NAV + V1_TERRAIN + ["map_server", "map_manager"]
        else "bridge"
        if production and role == "bridge"
        else "initial"
    )


# ---------------------------------------------------------------------------
# 冻结 @1：入口策略（逐字复制自 readiness_policy.evaluate 的参数段与 entry_policy）
# ---------------------------------------------------------------------------


def _v1_finite(value):
    return isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(value)


def v1_parameter_checks(snapshot, *, mode, simulation, required_radius, startup_held):
    checks = []

    def check(name, passed, detail):
        checks.append({'项目': name, '通过': bool(passed), '详情': detail})

    parameters = snapshot.get('参数', {})

    def parameter(node, name, expected):
        actual = parameters.get(node, {}).get(name)
        if isinstance(expected, bool):
            good = actual is expected
        elif isinstance(expected, (float, int)):
            good = _v1_finite(actual) and abs(actual-expected) < 1e-6
        else:
            good = actual == expected
        check(node + '.' + name, good, {'实际': actual, '要求': expected})

    parameter('terrain_analysis', 'vehicleHeight', 0.65)
    parameter('terrain_analysis_ext', 'vehicleHeight', 0.65)
    parameter('terrain_analysis_ext', 'localTerrainMapTimeout', 0.3)
    parameter('loam_interface', 'base_frame', 'mid360_imu_ground_frame')
    parameter('loam_interface', 'lidar_frame', 'mid360_imu_level_frame')
    if mode == 'mapping':
        for key, value in {'base_frame': 'fake_yaw_base', 'transform_publish_period': 0.0,
                           'use_scan_matching': False, 'do_loop_closing': False,
                           'minimum_travel_distance': 0.0, 'minimum_time_interval': 0.2}.items():
            parameter('slam_toolbox', key, value)
    else:
        if startup_held:
            parameter('safety_gate', 'startup_inhibit', True)
        nodes = V1_NAVIGATION_NODES + (() if simulation else ('map_server',))
        for node in nodes:
            state = snapshot.get('生命周期', {}).get(node)
            check(node + ' 已激活', state == 3, {'实际状态ID': state, '要求': 3})
        velocity_topics = {
            '/cmd_vel_sim' if simulation else '/cmd_vel_gated': 'cmd_vel_adapter',
            '/cmd_vel_safe_sim' if simulation else '/cmd_vel': 'safety_gate',
        }
        for topic, owner in velocity_topics.items():
            publishers = snapshot.get('速度发布者', {}).get(topic, [])
            check(topic + ' 唯一发布者', publishers == [owner], publishers)
        for name in ('enabled', 'require_sensor_health', 'require_localization_status',
                     'require_frame_status', 'require_terrain'):
            parameter('safety_gate', name, True)
        parameter('safety_gate', 'require_bridge_status', not simulation)
        parameter('safety_gate', 'terrain_timeout_s', 0.3)
        parameter('cmd_vel_adapter', 'source_frame', 'fake_yaw_base')
        parameter('cmd_vel_adapter', 'target_frame', 'big_yaw_link')
        parameter('controller_server', 'FollowPath.motion_model', 'Omni')
        for node in ('local_costmap/local_costmap', 'global_costmap/global_costmap'):
            parameter(node, 'robot_base_frame', 'fake_yaw_base')
            node_params = parameters.get(node, {})
            radius = node_params.get('robot_radius')
            radius_ok = _v1_finite(radius) and radius > 0
            if required_radius is not None:
                radius_ok = radius_ok and radius >= required_radius
            elif not simulation:
                radius_ok = False
            check(node + ' 通行半径', radius_ok,
                  {'实际': radius, '要求最小半径': required_radius,
                   '说明': '实车必须填写包含旋转包络和余量的最小半径'})
            footprint = node_params.get('footprint')
            check(node + ' 使用圆形包络', isinstance(footprint, str) and footprint.strip() in ('', '[]'),
                  {'footprint': footprint})
            inflation = node_params.get('inflation_layer.inflation_radius')
            check(node + ' 膨胀覆盖车体', _v1_finite(radius) and _v1_finite(inflation) and inflation >= radius,
                  {'robot_radius': radius, 'inflation_radius': inflation})
            plugins = node_params.get('plugins', [])
            check(node + ' 障碍与膨胀插件', isinstance(plugins, list) and
                  {'intensity_voxel_layer', 'inflation_layer'}.issubset(plugins), plugins)
            source = 'terrain_map_ext' if node.startswith('global') else 'terrain_map'
            for key, value in {
                'enabled': True, 'min_obstacle_intensity': .05, 'max_obstacle_intensity': .65,
                'observation_sources': source, source+'.topic': '/'+source,
                source+'.expected_update_rate': .3,
            }.items():
                parameter(node, 'intensity_voxel_layer.'+key, value)
        if not simulation:
            parameter('global_costmap/global_costmap', 'rolling_window', False)
            for node in ('local_costmap/local_costmap', 'global_costmap/global_costmap'):
                parameter(node, 'plugins', ['static_layer', 'intensity_voxel_layer', 'inflation_layer'])
                for key, value in {
                    'track_unknown_space': True, 'use_maximum': False,
                    'static_layer.enabled': True, 'static_layer.map_topic': '/map',
                    'static_layer.map_subscribe_transient_local': True,
                    'static_layer.subscribe_to_updates': True,
                    'static_layer.footprint_clearing_enabled': False,
                    'intensity_voxel_layer.combination_method': 1,
                    'intensity_voxel_layer.footprint_clearing_enabled': False,
                    'inflation_layer.inflate_around_unknown': True,
                }.items():
                    parameter(node, key, value)
            parameter('planner_server', 'GridBased.allow_unknown', False)
            for key, value in {'vx_max': .35, 'vx_min': -.35, 'vy_max': .35, 'wz_max': 0.0}.items():
                parameter('controller_server', 'FollowPath.'+key, value)
            parameter('safety_gate', 'max_planar_speed_mps', 0.35)
            parameter('safety_gate', 'max_angular_speed_radps', 0.0)
            bridge = snapshot.get('话题', {}).get('/sentry_bridge/status', {})
            check('真实 bridge 在线且无待确认故障', bridge.get('串口模式') is True and
                  bridge.get('在线') is True and bridge.get('降级') is False, bridge)
    return checks


def v1_entry_policy(plan):
    data = plan.document
    request = data["request"]
    entry = request["entry"]
    if entry == "standalone_frame":
        return dict(status="supported", checks=[], runtime_health="not_observed")
    parameters = {
        n.lstrip("/"): v for p in data["processes"].values() for n, v in p["nodes"].items()
    }
    for node, values in data["defaults"].items():
        for key, row in values.items():
            parameters[node.lstrip("/")].setdefault(key, row["value"])
    checks = v1_parameter_checks(
        {"参数": parameters},
        mode="mapping" if entry == "first_trial/mapping" else "navigation",
        simulation=entry == "simulation",
        required_radius=request["robot_radius"],
        startup_held=entry != "simulation",
    )
    # Select the unchanged pure parameter predicates, never synthetic health.
    selected = [
        r
        for r in checks
        if any(
            r["项目"].startswith(node + ".")
            or r["项目"].startswith(node + " ")
            and r["项目"].split(" ", 1)[1] in ("通行半径", "使用圆形包络", "膨胀覆盖车体", "障碍与膨胀插件")
            for node in parameters
        )
    ]
    if "bridge" in data["processes"]:
        bridge = data["processes"]["bridge"]["nodes"]["/sentry_bridge"]
        selected.append(
            {
                "项目": "真实桥启动设置",
                "通过": bridge.get("use_serial") is True
                and bridge.get("mock_serial") is False
                and bridge.get("decision_default_permit") is False,
                "详情": bridge,
            }
        )
    return dict(
        status="supported" if all(r["通过"] for r in selected) else "policy_not_supported",
        checks=selected,
        runtime_health="not_observed",
    )


# ---------------------------------------------------------------------------
# 版本 registry
# ---------------------------------------------------------------------------


@dataclass(frozen=True)
class EntryContract:
    scope: str
    suffix: str
    policy: str
    modules: tuple
    normalize_request: Callable
    role_set: Callable
    expected_remaps: Callable
    inactive_parameters: Callable
    default_contracts: Callable
    lifecycle: frozenset
    stage_of: Callable
    entry_policy: Callable
    roles: dict
    coverage_check: Callable | None = None


CONTRACTS = {}


def register(version, contract):
    if type(version) is not int or version < 1:
        raise ValueError("Entry contract version must be a positive int")
    if version in CONTRACTS:
        raise ValueError("Entry contract version already registered: " + str(version))
    if contract.scope != "entry@" + str(version) or contract.suffix != "@" + str(version):
        raise ValueError("Entry contract version/scope mismatch: " + str(version))
    CONTRACTS[version] = contract


def current():
    return CONTRACTS[max(CONTRACTS)]


def contract_for(scope):
    """按 scope 字段分派契约；未知或伪造版本明确拒绝，不回退到最新实现。"""
    match = re.fullmatch(r"entry@([1-9][0-9]*)", scope) if isinstance(scope, str) else None
    if match is None or int(match.group(1)) not in CONTRACTS:
        raise ValueError("Unsupported entry plan scope: " + repr(scope))
    return CONTRACTS[int(match.group(1))]


register(
    1,
    EntryContract(
        scope="entry@1",
        suffix="@1",
        policy="readiness@1",
        modules=V1_MODULES,
        normalize_request=v1_normalize_request,
        role_set=v1_role_set,
        expected_remaps=v1_expected_remaps,
        inactive_parameters=v1_inactive_parameters,
        default_contracts=v1_default_contracts,
        lifecycle=V1_LIFECYCLE,
        stage_of=v1_stage_of,
        entry_policy=v1_entry_policy,
        roles=V1_ROLES,
        coverage_check=None,
    ),
)


# 冻结 @2（2026-10-18）：P4 的角色/接线/defaults/inactive/策略与 @1
# 函数逐项相等（由迁移前测试与真实 @2 bundle 固定）；复用已冻结副本，
# 只补原 @2 唯一新增的 lio_timeout_s 覆盖要求及当时的模块表。
# 不引用 entry.py 的现行函数，也不把新 scan_gate/executor 输入补到旧证据。
def v2_lio_timeout_coverage(data, request):
    process = data['processes'].get('pose_adapter')
    if process is None:
        return
    value = process['nodes']['/pose_adapter'].get('lio_timeout_s')
    if type(value) is not float or not math.isfinite(value) or value < 0.0:
        raise ValueError('entry@2: pose_adapter lio_timeout_s must be an explicit finite non-negative float')


V2_MODULES = V1_MODULES + ('sentry_bringup.entry_contracts',)
register(2, replace(CONTRACTS[1], scope='entry@2', suffix='@2', modules=V2_MODULES,
                    coverage_check=v2_lio_timeout_coverage))
