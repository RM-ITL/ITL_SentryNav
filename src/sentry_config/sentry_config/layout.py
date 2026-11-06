"""Functional configuration layout; data paths, not a second parameter/default source.

Source callers supply an explicit workspace. Runtime callers use the installed
sentry_config share only. Package-local paths are installation destinations;
there is no source-tree fallback when an installed input is missing.
"""
from pathlib import Path
import math
import re

from .core import load_yaml

FRAGMENTS = ("common", "terrain", "terrain_static", "terrain_rolling", "simulation", "scan_legacy")
# Installation slot identities are code contracts. Source paths/values remain data.
# A missing slot must never reactivate a stale package-local maintenance copy.
ASSET_TARGETS = frozenset('''
sentry_sensor_pipeline/config/mid360_livox.json
sentry_sensor_pipeline/config/mapping_scan_gate.yaml
sentry_sensor_pipeline/config/real_sensor_bag_qos.yaml
sentry_sensor_pipeline/config/real_navigation_bag_qos.yaml
sentry_localization/config/point_lio_mid360.yaml
sentry_localization/config_sources/point_lio_simulation.yaml
sentry_localization/config/self_filter_chassis_520.yaml
sentry_localization/config/self_filter_chassis_520_near.yaml
sentry_localization/config/mapping_projection.yaml
sentry_localization/config/slam_toolbox_lio_mapping.yaml
sentry_description/config/geometry.yaml
sentry_description/model_sources/sentry.urdf.xacro.in
sentry_bringup/config/fastdds_unicast.xml
sentry_simulation/config/runtime.yaml
sentry_simulation/config/body_profiles.yaml
sentry_simulation/config/executor.yaml
sentry_simulation/config/fastdds_udp_loopback.xml
sentry_simulation/config/ros_gz_bridge.yaml
sentry_simulation/config/force_control_plugin.sdf
sentry_simulation/model_sources/sentry.sdf.in
sisyphus_nav/rviz/remote_navigation.rviz
sisyphus_nav/rviz/mid360_raw.rviz
sisyphus_nav/behavior_trees/navigate_w_recovery.xml
sisyphus_nav/behavior_trees/navigate_through_poses_w_recovery.xml
sentry_odin_overlay/config/odin1_adapter.yaml
sentry_odin_overlay/config/odin1_tf_monitor.yaml
'''.split())
COMPONENT_FILES = {"sensor": "sensors/pipeline.yaml", "livox": "sensors/livox_driver.yaml",
                   "pose": "localization/pose_adapter.yaml"}
# Coverage/types are code contracts, not a second set of numerical defaults.
COMPONENT_TYPES = {
    'sensor': {
        **dict.fromkeys(('use_sim_time', 'require_custom_msg'), bool),
        **dict.fromkeys(('input_custom_topic', 'output_custom_topic', 'input_cloud_frame',
                         'input_imu_frame', 'input_cloud_topic', 'input_imu_topic', 'output_cloud_topic',
                         'output_imu_topic', 'output_health_topic', 'output_imu_frame'), str),
        **dict.fromkeys(('max_measurement_age_s', 'max_future_s', 'max_scan_span_s',
                         'expected_cloud_hz', 'expected_imu_hz', 'min_cloud_hz', 'min_imu_hz',
                         'window_s', 'health_publish_hz'), float),
    },
    'livox': {
        **dict.fromkeys(('frame_id', 'cmdline_input_bd_code', 'user_config_path', 'lvx_file_path'), str),
        **dict.fromkeys(('xfer_format', 'multi_topic', 'data_src', 'output_data_type'), int),
        'publish_freq': float,
    },
    'pose': {
        **dict.fromkeys(('input_odom_topic', 'output_odom_topic', 'health_topic', 'odom_frame',
                         'fake_base_frame', 'big_yaw_frame', 'lio_body_frame',
                         'expected_lio_parent_frame_id', 'expected_lio_child_frame_id'), str),
        'z_offset': float, 'use_sim_time': bool, 'lio_timeout_s': float,
    },
}


def validate_component(role, values):
    wanted = COMPONENT_TYPES[role]
    if set(values) != set(wanted):
        raise ValueError(f'{role}: component parameter coverage mismatch; missing={sorted(set(wanted)-set(values))}, '
                         f'unknown={sorted(set(values)-set(wanted))}')
    for name, kind in wanted.items():
        value = values[name]
        if type(value) is not kind or (kind is float and not math.isfinite(value)):
            raise ValueError(f'{role}.{name}: expected finite {kind.__name__}')
        if kind is str and not value:
            raise ValueError(f'{role}.{name}: expected a nonempty string')
    if role == 'sensor':
        nonnegative = ('max_measurement_age_s', 'max_future_s')
        for name, kind in wanted.items():
            if kind is float and (values[name] < 0 if name in nonnegative else values[name] <= 0):
                raise ValueError(f'{role}.{name}: invalid time/frequency bound')
        period_ns = 1e9 / values['health_publish_hz']
        if not 1.0 <= period_ns < 2**63:
            raise ValueError('sensor.health_publish_hz: period must fit positive int64 nanoseconds')
        for kind in ('cloud', 'imu'):
            if values[f'min_{kind}_hz'] > values[f'expected_{kind}_hz']:
                raise ValueError(f'{role}: minimum frequency exceeds expected {kind} frequency')
    elif role == 'pose' and values['lio_timeout_s'] < 0:
        raise ValueError('pose.lio_timeout_s: must be non-negative')
    elif role == 'livox':
        if values['publish_freq'] <= 0 or values['xfer_format'] not in range(5) or values['multi_topic'] not in (0, 1):
            raise ValueError('livox: invalid frequency/format/topic mode')
        if values['data_src'] < 0 or values['output_data_type'] < 0:
            raise ValueError('livox: negative source/output mode')
        # The locked driver clamps before constructing Lddc, while the parameter
        # service still returns the original request. Refuse that false adoption.
        if not .5 <= values['publish_freq'] <= 100.0:
            raise ValueError('livox.publish_freq: driver supports 0.5..100 Hz; refusing silent clamp')


def config_root(workspace=None):
    if workspace is not None:
        return Path(workspace).resolve() / "config"
    from ament_index_python.packages import get_package_share_directory
    return Path(get_package_share_directory("sentry_config")) / "config"


def relative_path(value):
    if (not isinstance(value, str) or not re.fullmatch(r"[A-Za-z0-9_./-]+", value)
            or value.startswith("/") or any(part in ("", ".", "..") for part in value.split("/"))):
        raise ValueError("Invalid configuration resource path: " + repr(value))
    return value


def load_layout(root, snapshot=None, *, prefix="config_layout", manifest="resources.yaml"):
    from .plan import stable_read
    path = Path(root) / relative_path(manifest)
    raw = (snapshot.read(prefix + "/resources.yaml", path, max_bytes=1024 * 1024)
           if snapshot is not None else stable_read(path, max_bytes=1024 * 1024))
    value = load_yaml(raw.decode())
    if set(value) != {"schema_version", "assets", "nav2_fragments"} or type(value["schema_version"]) is not int or value["schema_version"] != 1:
        raise ValueError("Unsupported resources.yaml schema")
    assets, fragments = value["assets"], value["nav2_fragments"]
    if not isinstance(assets, dict) or set(assets) != ASSET_TARGETS:
        raise ValueError('Resource asset coverage mismatch: all registered installation slots are required')
    for target, source in assets.items():
        relative_path(target)
        relative_path(source)
        if len(target.split("/")) < 3 or not re.fullmatch(r"[a-z][a-z0-9_]*", target.split("/")[0]):
            raise ValueError("Invalid package asset destination: " + target)
    if not isinstance(fragments, dict) or set(fragments) != set(FRAGMENTS):
        raise ValueError("Nav2 source set must contain the six registered logical fragments")
    seen = set()
    for name, sources in fragments.items():
        if not isinstance(sources, list) or not sources or len(sources) > 32:
            raise ValueError("Invalid fragment source list: " + name)
        for source in sources:
            relative_path(source)
            if not source.endswith(".yaml") or source in seen:
                raise ValueError("Duplicated/invalid Nav2 maintenance source: " + str(source))
            seen.add(source)
    return value


def source_asset(workspace, package, relative, snapshot=None):
    """Resolve registered source assets; unregistered code/generated assets stay in src."""
    root = config_root(workspace)
    layout = load_layout(root, snapshot)
    source = layout["assets"].get(package + "/" + relative)
    return root / source if source is not None else Path(workspace) / "src" / package / relative


def component_defaults(root=None, snapshot=None):
    """Read explicit component inputs (topics, budgets, rates); no code-held values."""
    from .plan import stable_read
    from .ros_yaml import parse
    root = Path(root) if root is not None else config_root()
    result = {}
    for role, relative in COMPONENT_FILES.items():
        path = root / relative
        raw = (snapshot.read("component_config/" + relative, path, max_bytes=1024 * 1024)
               if snapshot is not None else stable_read(path, max_bytes=1024 * 1024))
        document = parse(raw.decode())
        if set(document) != {"/**"}:
            raise ValueError("Component source requires one /** selector: " + relative)
        result[role] = document["/**"]
        validate_component(role, result[role])
    return result


def simulation_runtime(path):
    """Validate legacy Gazebo launch settings; values are not safety/readiness evidence."""
    from .plan import stable_read
    return simulation_runtime_bytes(stable_read(path, max_bytes=1024 * 1024))


def simulation_runtime_bytes(raw):
    """Same validation for frozen bundle bytes, without reopening current configuration."""
    value = load_yaml(raw.decode())
    if (set(value) != {'schema_version', 'point_time_span_s', 'spawn', 'launch_delays'}
            or type(value['schema_version']) is not int or value['schema_version'] != 1):
        raise ValueError('Invalid simulation runtime schema')
    if (not isinstance(value['spawn'], dict) or not isinstance(value['launch_delays'], dict)
            or set(value['spawn']) != {'x', 'y', 'z', 'yaw'} or set(value['launch_delays']) != {
                'description', 'sensor', 'localization', 'execution', 'navigation'}):
        raise ValueError('Incomplete simulation runtime settings')
    for item in [value['point_time_span_s'], *value['spawn'].values()]:
        if type(item) is not str or not math.isfinite(float(item)):
            raise ValueError('Simulation CLI settings must be finite numeric strings')
    if float(value['point_time_span_s']) <= 0:
        raise ValueError('point_time_span_s must be positive')
    from .mppi_contract import validate_float32
    span = float(value['point_time_span_s'])
    validate_float32('point_time_span_s', span, consumer='simulation point time')
    # linspace(endpoint=False) with two valid points stores span/2 as the last
    # float time. Rounding that to zero selects Point-LIO's fallback time path.
    validate_float32('point_time_span_s.last_of_two', span / 2, consumer='simulation point time')
    if any(type(v) is not float or not math.isfinite(v) or v < 0 for v in value['launch_delays'].values()):
        raise ValueError('Simulation launch delays must be finite non-negative floats')
    return value


def body_profile(raw):
    """Validate nominal simulation geometry, distinct from a measured vehicle envelope."""
    value = load_yaml(raw.decode())
    if (set(value) != {'schema_version', 'nominal_520'} or type(value['schema_version']) is not int
            or value['schema_version'] != 1 or not isinstance(value['nominal_520'], dict)
            or set(value['nominal_520']) != {'x', 'y'}):
        raise ValueError('Invalid simulation body profile')
    dimensions = value['nominal_520']
    if any(type(v) is not float or not math.isfinite(v) or v <= 0 for v in dimensions.values()):
        raise ValueError('Simulation body dimensions must be finite positive floats')
    return dimensions


def validate_runtime_parameters(role, values):
    if role == 'scan_gate':
        if set(values) != {'min_valid_ranges'} or type(values['min_valid_ranges']) is not int or values['min_valid_ranges'] < 1:
            raise ValueError('scan_gate min_valid_ranges must be an explicit positive integer')
        return
    if role != 'sim_executor' or set(values) != {'joint_timeout_s', 'max_accel', 'publish_rate_hz'}:
        raise ValueError('Simulation executor configuration coverage mismatch')
    for name, value in values.items():
        if type(value) is not float or not math.isfinite(value) or (value <= 0 if name == 'publish_rate_hz' else value < 0):
            raise ValueError('Invalid/missing explicit sim_executor ' + name)
    if not 1.0 <= 1e9 / values['publish_rate_hz'] < 2**63:
        raise ValueError('sim_executor.publish_rate_hz: period must fit positive int64 nanoseconds')


def check_runtime_sources(root):
    """Check project-owned supplementary sources without starting any nodes."""
    from .plan import stable_read
    from .ros_yaml import parse
    root = Path(root)
    assets = load_layout(root)['assets']
    for key, role, node in (
            ('sentry_sensor_pipeline/config/mapping_scan_gate.yaml', 'scan_gate', '/mapping_scan_gate'),
            ('sentry_simulation/config/executor.yaml', 'sim_executor', '/sim_chassis_executor')):
        document = parse(stable_read(root / assets[key], max_bytes=1024 * 1024).decode())
        if set(document) != {node}:
            raise ValueError('Supplementary node selector mismatch: ' + key)
        validate_runtime_parameters(role, document[node])
    simulation_runtime(root / assets['sentry_simulation/config/runtime.yaml'])
    body_profile(stable_read(root / assets['sentry_simulation/config/body_profiles.yaml'], max_bytes=1024 * 1024))

