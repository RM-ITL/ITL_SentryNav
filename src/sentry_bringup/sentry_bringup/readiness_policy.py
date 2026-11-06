"""Readiness@2: structural invariants plus this bundle's values and YAML budgets.

No operating-point approval constants. Historical readiness@1 is isolated in
legacy_readiness_policy and is never used for a newly compiled entry.
"""
import math
from . import health_state_contract as health_contract

COMMON_TOPICS = {
    '/sensor/mid360/health': (None, None, None), '/localization/status': (None, None, None),
    '/odom': (None, None, 'odom'), '/terrain_map': (None, None, 'odom'),
    '/terrain_map_ext': (None, None, 'odom'),
}
NAVIGATION_NODES = ('controller_server', 'planner_server', 'behavior_server',
                    'bt_navigator', 'smoother_server', 'waypoint_follower')
TF_CHAIN = ('map->odom', 'odom->fake_yaw_base', 'fake_yaw_base->big_yaw_link',
            'big_yaw_link->mid360_frame', 'mid360_frame->mid360_imu_frame',
            'fake_yaw_base->mid360_imu_level_frame', 'fake_yaw_base->mid360_imu_ground_frame')


def finite(value):
    return type(value) in (int, float) and math.isfinite(value)


def json_safe(value):
    if isinstance(value, float) and not math.isfinite(value):
        return '非有限数：' + str(value)
    if isinstance(value, dict):
        return {key: json_safe(item) for key, item in value.items()}
    if isinstance(value, (tuple, list)):
        return [json_safe(item) for item in value]
    return value


def transport_limits(settings, topic):
    return settings['topics'][topic] if settings is not None else None


def adapter_readiness(data, settings=None):
    if '结构状态' in data:
        return health_contract.adapter_state(data, transport_limits(settings, '/sentry_frame_adapter/status'))
    if (data.get('源坐标系') != 'fake_yaw_base' or data.get('目标坐标系') != 'big_yaw_link' or
            data.get('缺失') is not False or data.get('重复') is not False):
        return None
    if data.get('健康') is True and data.get('过期') is False and data.get('诊断') == 'fresh':
        return '健康'
    if data.get('健康') is False and data.get('过期') is True and data.get('诊断') == 'cmd_vel_stale':
        return '等待导航命令'
    return None


def gate_readiness(data, adapter, startup_held=False, settings=None):
    if '结构状态' in data:
        return health_contract.gate_state(data, adapter, startup_held,
            lambda value: adapter_readiness(value, settings), transport_limits(settings, '/safety_gate/status'))
    if startup_held:
        diagnostic = data.get('诊断', '')
        if (data.get('健康') is not False or data.get('降级') is not True or
                not diagnostic.startswith('startup_inhibit:')):
            return None
        data = dict(data, 诊断=diagnostic[len('startup_inhibit:'):])
        data['健康'] = data['诊断'] in ('ok', 'speed_limited:ok')
        data['降级'] = not data['健康']
    state = adapter_readiness(adapter, settings)
    if (state == '健康' and data.get('健康') is True and data.get('降级') is False and
            data.get('诊断') in ('ok', 'speed_limited:ok')):
        return '健康'
    if (state == '等待导航命令' and data.get('健康') is False and data.get('降级') is True and
            data.get('诊断') == 'frame:unhealthy'):
        return '等待导航命令'
    return None


def expectations(plan):
    """Extract typed expectations and the static mount from the frozen plan only."""
    from xml.etree import ElementTree as ET
    data = plan.document
    parameters = {node.lstrip('/'): values for p in data['processes'].values()
                  for node, values in p['nodes'].items()}
    for node, defaults in data['defaults'].items():
        for key, row in defaults.items():
            parameters[node.lstrip('/')].setdefault(key, row['value'])
    mount = None
    description = parameters.get('robot_state_publisher', {}).get('robot_description')
    if description:
        for joint in ET.fromstring(description).findall('joint'):
            parent, child = joint.find('parent'), joint.find('child')
            if parent is None or child is None or (parent.get('link'), child.get('link')) != ('big_yaw_link', 'mid360_frame'):
                continue
            origin = joint.find('origin')
            xyz = [float(v) for v in origin.get('xyz', '0 0 0').split()]
            roll, pitch, yaw = [float(v) / 2 for v in origin.get('rpy', '0 0 0').split()]
            cr, sr, cp, sp, cy, sy = math.cos(roll), math.sin(roll), math.cos(pitch), math.sin(pitch), math.cos(yaw), math.sin(yaw)
            mount = {'xyz': xyz, 'q': [sr*cp*cy-cr*sp*sy, cr*sp*cy+sr*cp*sy,
                                       cr*cp*sy-sr*sp*cy, cr*cp*cy+sr*sp*sy]}
    return parameters, mount


def evaluate(snapshot, mode='navigation', simulation=False, required_radius=None,
             lidar_mount='inverted_520', startup_held=False, *, expected_parameters=None,
             settings=None, expected_mount=None, velocity_topics=None):
    if settings is None or expected_parameters is None:
        raise ValueError('Readiness requires frozen YAML budgets and plan parameter expectations')
    checks = []
    def check(name, passed, detail):
        checks.append({'项目': name, '通过': bool(passed), '详情': detail})
    topics = {name: spec[2] for name, spec in COMMON_TOPICS.items()}
    if mode == 'mapping':
        topics.update({'/mapping/scan': 'fake_yaw_base', '/map': 'map'})
    else:
        topics.update({'/local_costmap/costmap_raw': 'odom', '/global_costmap/costmap_raw': 'map',
                       '/safety_gate/status': None, '/sentry_frame_adapter/status': None})
        if not simulation:
            topics.update({'/map': 'map', '/sentry_bridge/status': None})
    for name, frame in topics.items():
        min_hz, max_age = settings['topics'][name]
        if mode == 'navigation' and name == '/map':
            min_hz = max_age = None  # Static map is intentionally latched, not a live stream.
        data = snapshot.get('话题', {}).get(name, {})
        good = data.get('数量', 0) > 0 and data.get('发布者数') == 1 and data.get('合法') is True
        if min_hz is not None:
            good = good and finite(data.get('频率')) and data['频率'] >= min_hz
        if max_age is not None:
            good = good and all(finite(data.get(k)) and 0 <= data[k] <= max_age for k in ('接收年龄', '测量年龄'))
        good = good and (not frame or data.get('frame') == frame) and data.get('回退次数', 0) == 0
        if mode == 'mapping' and name == '/map':
            good = good and data.get('数量', 0) >= settings['mapping_min_messages'] and data.get('推进次数', 0) >= settings['mapping_min_advances']
        check(name, good, data)
    for topic in ('/sensor/mid360/health', '/localization/status'):
        data = snapshot.get('话题', {}).get(topic, {})
        duration = data.get('连续健康秒')
        check(topic + ' 连续健康', data.get('健康') is True and finite(duration) and duration >= settings['healthy_for_s'], data)
    for topic, component in health_contract.COMPANIONS.items():
        data = snapshot.get('话题', {}).get(topic, {})
        if '结构状态' in data and (mode == 'navigation' or component in (1, 2)):
            check(topic + ' 结构化状态', health_contract.compatible_state(data, component, settings['topics'][topic]) is not None, data['结构状态'])
    if mode == 'navigation':
        adapter = snapshot.get('话题', {}).get('/sentry_frame_adapter/status', {})
        gate = snapshot.get('话题', {}).get('/safety_gate/status', {})
        if '结构状态' in gate:
            required = 55 if simulation else 63  # Source bitmask, not an operating threshold.
            state = gate['结构状态']
            check('safety_gate 健康源掩码', isinstance(state, dict) and state.get('required_sources') == required, state)
        for topic, data, state in (
            ('/sentry_frame_adapter/status', adapter, adapter_readiness(adapter, settings)),
            ('/safety_gate/status', gate, gate_readiness(gate, adapter, startup_held, settings))):
            stable = data.get('连续可用秒')
            check(topic + ' 运行状态', state is not None and finite(stable) and stable >= settings['ready_for_s'], data)
    edges = snapshot.get('TF', {})
    for name in TF_CHAIN:
        data = edges.get(name, {})
        good = data.get('来源数') == 1 and data.get('来源可辨识') is True and data.get('合法') is True
        good = good and sum(edge.split('->')[-1] == name.split('->')[-1] for edge in edges) == 1
        if name in ('odom->fake_yaw_base', 'fake_yaw_base->big_yaw_link'):
            age = data.get('年龄')
            good = good and data.get('静态') is False and finite(age) and 0 <= age <= settings['tf_max_age_s']
        else:
            good = good and data.get('静态') is True
        check('TF ' + name, good, data)
    identity = edges.get('map->odom', {})
    check('lio_only 恒等 map→odom', identity.get('平移') == [0., 0., 0.] and identity.get('旋转') in ([0., 0., 0., 1.], [0., 0., 0., -1.]), identity)
    mount = edges.get('big_yaw_link->mid360_frame', {})
    xyz, quat = mount.get('平移', []), mount.get('旋转', [])
    good = expected_mount is not None and len(xyz) == 3 and len(quat) == 4 and all(finite(v) for v in xyz + quat)
    if good:
        good = max(abs(a-b) for a,b in zip(xyz, expected_mount['xyz'])) < 1e-5 and abs(abs(sum(a*b for a,b in zip(quat, expected_mount['q'])))-1) < 1e-5
    check('实际安装 preset 为 ' + lidar_mount, good, mount)

    parameters = snapshot.get('参数', {})
    def parameter(node, name, expected=None):
        if expected is None:
            expected = expected_parameters.get(node, {}).get(name)
        actual = parameters.get(node, {}).get(name)
        good = expected is not None and type(actual) is type(expected) and actual == expected
        check(node + '.' + name, good, {'实际': actual, '要求': expected})
    for node, keys in {'terrain_analysis': ('vehicleHeight',),
                       'terrain_analysis_ext': ('vehicleHeight', 'localTerrainMapTimeout')}.items():
        for key in keys:
            parameter(node, key)
    parameter('loam_interface', 'base_frame', 'mid360_imu_ground_frame')
    parameter('loam_interface', 'lidar_frame', 'mid360_imu_level_frame')
    if mode == 'mapping':
        parameter('slam_toolbox', 'base_frame', 'fake_yaw_base')
        parameter('slam_toolbox', 'transform_publish_period', 0.0)  # map→odom has another owner.
        for key in ('use_scan_matching', 'do_loop_closing', 'minimum_travel_distance', 'minimum_time_interval'):
            parameter('slam_toolbox', key)
    else:
        if startup_held:
            parameter('safety_gate', 'startup_inhibit', True)
        for node in NAVIGATION_NODES + (() if simulation else ('map_server',)):
            check(node + ' 已激活', snapshot.get('生命周期', {}).get(node) == 3, snapshot.get('生命周期', {}).get(node))
        adapter_topic, gate_topic = velocity_topics or (
            ('/cmd_vel_sim', '/cmd_vel_safe_sim') if simulation else ('/cmd_vel_gated', '/cmd_vel'))
        for topic, owner in {adapter_topic: 'cmd_vel_adapter', gate_topic: 'safety_gate'}.items():
            check(topic + ' 唯一发布者', snapshot.get('速度发布者', {}).get(topic) == [owner], snapshot.get('速度发布者', {}).get(topic))
        for name in ('enabled', 'require_sensor_health', 'require_localization_status', 'require_frame_status', 'require_terrain'):
            parameter('safety_gate', name, True)
        parameter('safety_gate', 'require_bridge_status', not simulation)
        for key in ('terrain_timeout_s', 'max_planar_speed_mps', 'max_angular_speed_radps'):
            parameter('safety_gate', key)
        parameter('cmd_vel_adapter', 'source_frame', 'fake_yaw_base')
        parameter('cmd_vel_adapter', 'target_frame', 'big_yaw_link')
        parameter('controller_server', 'FollowPath.motion_model', 'Omni')
        for key in ('vx_max', 'vx_min', 'vy_max', 'wz_max'):
            parameter('controller_server', 'FollowPath.' + key)
        for node in ('local_costmap/local_costmap', 'global_costmap/global_costmap'):
            parameter(node, 'robot_base_frame', 'fake_yaw_base')
            values = parameters.get(node, {}); radius = values.get('robot_radius')
            good = finite(radius) and radius > 0 and (required_radius is not None and radius >= required_radius or simulation)
            check(node + ' 通行半径', good, {'实际': radius, '要求最小半径': required_radius})
            parameter(node, 'robot_radius')
            check(node + ' 使用圆形包络', isinstance(values.get('footprint'), str) and values['footprint'].strip() in ('', '[]'), values.get('footprint'))
            inflation = values.get('inflation_layer.inflation_radius')
            check(node + ' 膨胀覆盖车体', finite(radius) and finite(inflation) and inflation >= radius, values)
            source = 'terrain_map_ext' if node.startswith('global') else 'terrain_map'
            for key in ('min_obstacle_intensity', 'max_obstacle_intensity', source + '.expected_update_rate'):
                parameter(node, 'intensity_voxel_layer.' + key)
            parameter(node, 'intensity_voxel_layer.enabled', True)
            parameter(node, 'intensity_voxel_layer.observation_sources', source)
            parameter(node, 'intensity_voxel_layer.' + source + '.topic', '/' + source)
            plugins = values.get('plugins', [])
            check(node + ' 障碍与膨胀插件', isinstance(plugins, list) and {'intensity_voxel_layer', 'inflation_layer'} <= set(plugins), plugins)
            if not simulation:
                parameter(node, 'plugins', ['static_layer', 'intensity_voxel_layer', 'inflation_layer'])
                for key, value in {'track_unknown_space': True, 'use_maximum': False, 'static_layer.enabled': True,
                    'static_layer.map_topic': '/map', 'static_layer.map_subscribe_transient_local': True,
                    'static_layer.subscribe_to_updates': True, 'static_layer.footprint_clearing_enabled': False,
                    'intensity_voxel_layer.combination_method': 1, 'intensity_voxel_layer.footprint_clearing_enabled': False,
                    'inflation_layer.inflate_around_unknown': True}.items():
                    parameter(node, key, value)
        if not simulation:
            parameter('global_costmap/global_costmap', 'rolling_window', False)
            parameter('planner_server', 'GridBased.allow_unknown', False)
            bridge = snapshot.get('话题', {}).get('/sentry_bridge/status', {})
            check('真实 bridge 在线且无待确认故障', bridge.get('串口模式') is True and bridge.get('在线') is True and bridge.get('降级') is False, bridge)
    return checks
