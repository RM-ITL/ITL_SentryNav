"""Pure existing readiness rules, shared with static plan admission."""
import math
from . import legacy_health_state_contract as health_contract

COMMON_TOPICS = {
    '/sensor/mid360/health': (5.0, 0.3, None),
    '/localization/status': (5.0, 0.3, None),
    '/odom': (5.0, 0.3, 'odom'),
    '/terrain_map': (5.0, 0.3, 'odom'),
    '/terrain_map_ext': (5.0, 0.3, 'odom'),
}
NAVIGATION_NODES = ('controller_server', 'planner_server', 'behavior_server',
                    'bt_navigator', 'smoother_server', 'waypoint_follower')
TF_CHAIN = ('map->odom', 'odom->fake_yaw_base', 'fake_yaw_base->big_yaw_link',
            'big_yaw_link->mid360_frame', 'mid360_frame->mid360_imu_frame',
            'fake_yaw_base->mid360_imu_level_frame',
            'fake_yaw_base->mid360_imu_ground_frame')


def finite(value):
    return isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(value)


def json_safe(value):
    """异常数值也必须能写出诊断，不能让 JSON 输出掩盖原始故障。"""
    if isinstance(value, float) and not math.isfinite(value):
        return '非有限数：' + str(value)
    if isinstance(value, dict):
        return {key: json_safe(item) for key, item in value.items()}
    if isinstance(value, (tuple, list)):
        return [json_safe(item) for item in value]
    return value


def adapter_readiness(data):
    """仅接受结构与诊断一致的健康/无新命令状态，不用文本覆盖故障位。"""
    if '结构状态' in data:
        return health_contract.adapter_state(data)
    if (data.get('源坐标系') != 'fake_yaw_base' or data.get('目标坐标系') != 'big_yaw_link' or
            data.get('缺失') is not False or data.get('重复') is not False):
        return None
    if data.get('健康') is True and data.get('过期') is False and data.get('诊断') == 'fresh':
        return '健康'
    if data.get('健康') is False and data.get('过期') is True and data.get('诊断') == 'cmd_vel_stale':
        return '等待导航命令'
    return None


def gate_readiness(data, adapter, startup_held=False):
    """门的豁免必须由 adapter 证据解释，混合故障、恢复保持和旁通都不能通过。"""
    if '结构状态' in data:
        return health_contract.gate_state(data, adapter, startup_held, adapter_readiness)
    if startup_held:
        diagnostic = data.get('诊断', '')
        if (data.get('健康') is not False or data.get('降级') is not True or
                not diagnostic.startswith('startup_inhibit:')):
            return None
        data = dict(data, 诊断=diagnostic[len('startup_inhibit:'):])
        data['健康'] = data['诊断'] in ('ok', 'speed_limited:ok')
        data['降级'] = not data['健康']
    state = adapter_readiness(adapter)
    if (state == '健康' and data.get('健康') is True and data.get('降级') is False and
            data.get('诊断') in ('ok', 'speed_limited:ok')):
        return '健康'
    # adapter 等待 Goal 时仍定频输出零速。门自己的 cmd_vel_stale 是输入断流/接线故障，
    # 且它可能遮住门的其他缺源诊断，不能与 adapter 的同名等待原因混为一谈。
    if (state == '等待导航命令' and data.get('健康') is False and data.get('降级') is True and
            data.get('诊断') == 'frame:unhealthy'):
        return '等待导航命令'
    return None


def evaluate(snapshot, mode='navigation', simulation=False, required_radius=None,
             lidar_mount='inverted_520', startup_held=False):
    """只根据已取得的证据判断；缺失值不能用节点默认值补齐。"""
    checks = []

    def check(name, passed, detail):
        checks.append({'项目': name, '通过': bool(passed), '详情': detail})

    topics = dict(COMMON_TOPICS)
    if mode == 'mapping':
        topics['/mapping/scan'] = (4.0, 0.3, 'fake_yaw_base')
        topics['/map'] = (None, 2.5, 'map')
    else:
        topics.update({
            '/local_costmap/costmap_raw': (1.0, 1.0, 'odom'),
            '/global_costmap/costmap_raw': (0.2, 3.0, 'map'),
            '/safety_gate/status': (10.0, 0.3, None),
            '/sentry_frame_adapter/status': (10.0, 0.3, None),
        })
        if not simulation:
            topics['/map'] = (None, None, 'map')
            topics['/sentry_bridge/status'] = (5.0, 0.3, None)
    for name, (min_hz, max_age, frame) in topics.items():
        data = snapshot.get('话题', {}).get(name, {})
        good = data.get('数量', 0) > 0 and data.get('发布者数') == 1 and data.get('合法', False)
        if min_hz is not None:
            good = good and finite(data.get('频率')) and data['频率'] >= min_hz
        if max_age is not None:
            good = good and all(finite(data.get(key)) and 0 <= data[key] <= max_age
                                for key in ('接收年龄', '测量年龄'))
        if frame:
            good = good and data.get('frame') == frame
        good = good and data.get('回退次数', 0) == 0
        if mode == 'mapping' and name == '/map':
            # 缓存、重复 header 或缺失推进证据均不能证明 SLAM 正在更新。
            # 静态导航地图不受这个刷新条件限制，也不要求地图内容每次变化。
            good = (good and data.get('数量', 0) >= 3 and
                    data.get('推进次数', 0) >= 2)
        check(name, good, data)
    for topic in ('/sensor/mid360/health', '/localization/status'):
        data = snapshot.get('话题', {}).get(topic, {})
        check(topic + ' 连续健康', data.get('健康') is True and data.get('连续健康秒', 0) >= 2.0,
              {'连续健康秒': data.get('连续健康秒'), '诊断': data.get('诊断')})
    for topic, component in health_contract.COMPANIONS.items():
        data = snapshot.get('话题', {}).get(topic, {})
        if '结构状态' in data and (mode == 'navigation' or component in (
                health_contract.COMPONENT_SENSOR, health_contract.COMPONENT_LOCALIZATION)):
            valid = health_contract.compatible_state(data, component) is not None
            check(topic + ' 结构化状态', valid, data['结构状态'])
    if mode == 'navigation':
        adapter = snapshot.get('话题', {}).get('/sentry_frame_adapter/status', {})
        gate = snapshot.get('话题', {}).get('/safety_gate/status', {})
        if '结构状态' in gate:
            expected_sources = 55 if simulation else 63
            structured = gate['结构状态']
            actual_sources = structured.get('required_sources') if isinstance(structured, dict) else None
            check('safety_gate 健康源掩码',
                  actual_sources == expected_sources,
                  {'实际': actual_sources, '要求': expected_sources})
        for topic, data, state in (
                ('/sentry_frame_adapter/status', adapter, adapter_readiness(adapter)),
                ('/safety_gate/status', gate, gate_readiness(gate, adapter, startup_held))):
            stable = data.get('连续可用秒')
            check(topic + ' 运行状态', state is not None and finite(stable) and stable >= 2.0,
                  {'可用状态': state, '连续可用秒': stable, '实际状态': data})

    edges = snapshot.get('TF', {})
    for name in TF_CHAIN:
        data = edges.get(name, {})
        good = data.get('来源数') == 1 and data.get('来源可辨识') is True and data.get('合法') is True
        child = name.split('->')[1]
        parents = [edge for edge in edges if edge.split('->')[-1] == child]
        good = good and len(parents) == 1
        if name in ('odom->fake_yaw_base', 'fake_yaw_base->big_yaw_link'):
            good = good and data.get('静态') is False and finite(data.get('年龄')) and 0 <= data['年龄'] <= 0.3
        else:
            good = good and data.get('静态') is True
        check('TF ' + name, good, data)
    identity = edges.get('map->odom', {})
    check('lio_only 恒等 map→odom', identity.get('平移') == [0.0, 0.0, 0.0] and
          identity.get('旋转') in ([0.0, 0.0, 0.0, 1.0], [0.0, 0.0, 0.0, -1.0]), identity)
    expected_xyz = [0.0, 0.0, 0.16] if lidar_mount == 'inverted_520' else [0.0, 0.18, 0.18]
    expected_q = [math.sqrt(0.5), -math.sqrt(0.5), 0.0, 0.0] if lidar_mount == 'inverted_520' else [
        math.sin(-1.013416985 / 2), 0.0, 0.0, math.cos(-1.013416985 / 2)]
    mount = edges.get('big_yaw_link->mid360_frame', {})
    xyz, quat = mount.get('平移', []), mount.get('旋转', [])
    mount_ok = (len(xyz) == 3 and len(quat) == 4 and
                all(finite(value) for value in xyz + quat) and
                max(abs(a-b) for a, b in zip(xyz, expected_xyz)) < 1e-5 and
                abs(abs(sum(a*b for a, b in zip(quat, expected_q)))-1.0) < 1e-5)
    check('实际安装 preset 为 ' + lidar_mount, mount_ok, mount)

    parameters = snapshot.get('参数', {})

    def parameter(node, name, expected):
        actual = parameters.get(node, {}).get(name)
        if isinstance(expected, bool):
            good = actual is expected
        elif isinstance(expected, (float, int)):
            good = finite(actual) and abs(actual-expected) < 1e-6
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
        nodes = NAVIGATION_NODES + (() if simulation else ('map_server',))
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
            radius_ok = finite(radius) and radius > 0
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
            check(node + ' 膨胀覆盖车体', finite(radius) and finite(inflation) and inflation >= radius,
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


