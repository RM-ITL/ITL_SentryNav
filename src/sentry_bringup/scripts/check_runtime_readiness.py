#!/usr/bin/env python3
"""只读检查首轮平地建图/导航，不发速度、目标、生命周期切换或复位请求。"""

import argparse
import json
import math
from pathlib import Path
import signal
import subprocess
import tempfile
import time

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
             lidar_mount='inverted_520', startup_held=False, terrain_validity_mode='legacy'):
    """只根据已取得的证据判断；缺失值不能用节点默认值补齐。"""
    checks = []

    def check(name, passed, detail):
        checks.append({'项目': name, '通过': bool(passed), '详情': detail})

    topics = dict(COMMON_TOPICS)
    strict = terrain_validity_mode == 'strict' or any(
        snapshot.get('参数', {}).get(name, {}).get('strict_validity') is True
        for name in ('terrain_analysis', 'terrain_analysis_ext'))
    if strict:
        topics.update({name: (1.0, 0.3, 'odom') for name in
                       ('/terrain_map_status', '/terrain_map_ext_status')})
        consumer_topics = ('/mapping/projection_status', '/mapping/scan_gate_status',
                           '/mapping/slam_status') if mode == 'mapping' else (
                               '/local_costmap/terrain_consumer_status',
                               '/global_costmap/terrain_consumer_status')
        topics.update({name: (1.0, 0.3, None) for name in consumer_topics})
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
    if strict:
        for cloud, status in (('/terrain_map', '/terrain_map_status'),
                              ('/terrain_map_ext', '/terrain_map_ext_status')):
            data = snapshot.get('话题', {}).get(status, {})
            paired = (data.get('测量戳纳秒') is not None and data.get('测量戳纳秒') ==
                      snapshot.get('话题', {}).get(cloud, {}).get('测量戳纳秒'))
            check(status + ' 有效同帧证据', paired and data.get('健康') is True and
                  finite(data.get('剩余有效秒')) and data['剩余有效秒'] > 0, data)
        for topic in consumer_topics:
            data = snapshot.get('话题', {}).get(topic, {})
            check(topic + ' 实际消费许可', data.get('健康') is True and
                  finite(data.get('剩余有效秒')) and data['剩余有效秒'] > 0 and
                  finite(data.get('消费年龄')) and 0 <= data['消费年龄'] <= 0.3, data)
    for topic in ('/sensor/mid360/health', '/localization/status'):
        data = snapshot.get('话题', {}).get(topic, {})
        check(topic + ' 连续健康', data.get('健康') is True and data.get('连续健康秒', 0) >= 2.0,
              {'连续健康秒': data.get('连续健康秒'), '诊断': data.get('诊断')})
    if mode == 'navigation':
        adapter = snapshot.get('话题', {}).get('/sentry_frame_adapter/status', {})
        gate = snapshot.get('话题', {}).get('/safety_gate/status', {})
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
    if strict:
        for name in ('terrain_analysis', 'terrain_analysis_ext'):
            parameter(name, 'strict_validity', True)
            parameter(name, 'noDecayDis', 0.0)
        if mode == 'mapping':
            parameter('mapping_projection', 'strict_validity', True)
            parameter('slam_toolbox', 'strict_validity', True)
        else:
            parameter('safety_gate', 'require_terrain_status', True)
            parameter('safety_gate', 'require_terrain_consumers', True)
            for name in ('local_costmap/local_costmap', 'global_costmap/global_costmap'):
                parameter(name, 'intensity_voxel_layer.require_point_expiry', True)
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


def collect(mode, simulation, duration, startup_held=False):
    # 延迟导入，纯判断测试和 --help 不依赖已 source 的 ROS 环境。
    import rclpy
    from rclpy.node import Node
    from rclpy.parameter import Parameter
    from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, qos_profile_sensor_data
    from ament_index_python.packages import get_package_prefix
    from rcl_interfaces.srv import GetParameters
    from lifecycle_msgs.srv import GetState
    from nav_msgs.msg import Odometry, OccupancyGrid
    from nav2_msgs.msg import Costmap
    from sensor_msgs.msg import PointCloud2, LaserScan
    from sentry_interfaces.msg import (SensorHealth, BridgeStatus, TfContractStatus,
                                       TerrainCloudStatus, TerrainConsumerStatus)

    rclpy.init(args=[])
    node = Node('sentry_readiness_check', parameter_overrides=[Parameter('use_sim_time', value=simulation)])
    samples, subscriptions = {}, []
    latched = QoSProfile(depth=100, reliability=ReliabilityPolicy.RELIABLE,
                        durability=DurabilityPolicy.TRANSIENT_LOCAL)

    def ros_now():
        return node.get_clock().now().nanoseconds * 1e-9

    if simulation:
        # /clock 尚未发现时 ROS 时间为 0，不能把 0 到当前仿真时刻算进频率分母。
        clock_deadline = time.monotonic()+3.0
        while ros_now() <= 0.0 and time.monotonic() < clock_deadline:
            rclpy.spin_once(node, timeout_sec=.05)

    def stamp(message):
        return message.header.stamp.sec + message.header.stamp.nanosec * 1e-9

    def status_data(message):
        if isinstance(message, (TerrainCloudStatus, TerrainConsumerStatus)):
            expiry = message.valid_until.sec + message.valid_until.nanosec * 1e-9
            usable = (message.ground_valid and message.output_valid and not message.degraded
                      if isinstance(message, TerrainCloudStatus) else message.usable)
            return {'健康': usable and expiry > ros_now(), '诊断': message.diagnostic}
        if isinstance(message, TfContractStatus):
            return {'健康': message.healthy, '缺失': message.missing, '重复': message.duplicate,
                    '过期': message.stale, '源坐标系': message.source_frame,
                    '目标坐标系': message.target_frame, '诊断': message.diagnostic}
        if isinstance(message, SensorHealth):
            return {'健康': message.healthy, '降级': message.degraded, '诊断': message.diagnostic}
        return {}

    def observe(topic, message):
        now = ros_now()
        if simulation and now <= 0.0:
            return
        sample = samples.setdefault(topic, {'times': [], 'latest': None, '回退次数': 0,
                                            '推进次数': 0, 'healthy_since': now})
        source = stamp(message)
        if sample['latest'] is not None:
            previous = stamp(sample['latest'])
            sample['回退次数'] += int(source < previous)
            sample['推进次数'] += int(source > previous)
        sample['times'].append(now)
        sample['latest'] = message
        if isinstance(message, SensorHealth) and (not message.healthy or message.degraded):
            sample['healthy_since'] = now
        if topic in ('/sentry_frame_adapter/status', '/safety_gate/status'):
            adapter = samples.get('/sentry_frame_adapter/status', {})
            gate = samples.get('/safety_gate/status', {})
            adapter_data = status_data(adapter.get('latest'))
            for current, state in ((adapter, adapter_readiness(adapter_data)),
                                   (gate, gate_readiness(status_data(gate.get('latest')), adapter_data,
                                                         startup_held))):
                if current:
                    current.setdefault('ready_since', now)
                    if state is None:
                        current['ready_since'] = now

    specifications = [(name, SensorHealth, 10) for name in
                      ('/sensor/mid360/health', '/localization/status', '/safety_gate/status')]
    specifications += [('/odom', Odometry, qos_profile_sensor_data),
                       ('/sentry_frame_adapter/status', TfContractStatus, 10),
                       ('/terrain_map', PointCloud2, qos_profile_sensor_data),
                       ('/terrain_map_ext', PointCloud2, qos_profile_sensor_data),
                       ('/map', OccupancyGrid, latched),
                       ('/mapping/scan', LaserScan, qos_profile_sensor_data),
                       ('/sentry_bridge/status', BridgeStatus, 10),
                       ('/local_costmap/costmap_raw', Costmap, latched),
                       ('/global_costmap/costmap_raw', Costmap, latched)]
    specifications += [(name, TerrainCloudStatus, 10) for name in
                       ('/terrain_map_status', '/terrain_map_ext_status')]
    specifications += [(name, TerrainConsumerStatus, 10) for name in
                       ('/local_costmap/terrain_consumer_status', '/global_costmap/terrain_consumer_status',
                        '/mapping/projection_status', '/mapping/scan_gate_status', '/mapping/slam_status')]
    for name, kind, qos in specifications:
        def callback_for(topic):
            # 保持单参数回调，兼容本机 Humble 的 rclpy 接口。
            return lambda message: observe(topic, message)
        subscriptions.append(node.create_subscription(kind, name, callback_for(name), qos))
    queries = {
        'loam_interface': ['base_frame', 'lidar_frame'],
        'terrain_analysis': ['vehicleHeight', 'strict_validity', 'noDecayDis'],
        'terrain_analysis_ext': ['vehicleHeight', 'localTerrainMapTimeout', 'strict_validity', 'noDecayDis'],
    }
    if mode == 'mapping':
        queries['slam_toolbox'] = ['base_frame', 'transform_publish_period', 'use_scan_matching',
                                  'do_loop_closing', 'minimum_travel_distance', 'minimum_time_interval',
                                  'strict_validity']
        if node.count_publishers('/mapping/projection_status'):
            queries['mapping_projection'] = ['strict_validity']
    else:
        queries.update({
            'safety_gate': ['enabled', 'startup_inhibit', 'require_sensor_health', 'require_localization_status',
                            'require_frame_status', 'require_bridge_status', 'require_terrain',
                            'terrain_timeout_s', 'max_planar_speed_mps', 'max_angular_speed_radps',
                            'require_terrain_status', 'require_terrain_consumers'],
            'cmd_vel_adapter': ['source_frame', 'target_frame'],
            'controller_server': ['FollowPath.motion_model'],
            'local_costmap/local_costmap': ['robot_base_frame', 'robot_radius'],
            'global_costmap/global_costmap': ['robot_base_frame', 'robot_radius', 'rolling_window'],
        })
        queries['controller_server'] += ['FollowPath.'+key for key in ('vx_max', 'vx_min', 'vy_max', 'wz_max')]
        queries['planner_server'] = ['GridBased.allow_unknown']
        for costmap in ('local_costmap', 'global_costmap'):
            source = 'terrain_map_ext' if costmap == 'global_costmap' else 'terrain_map'
            queries[costmap+'/'+costmap] += ['footprint', 'plugins', 'inflation_layer.inflation_radius',
                'inflation_layer.inflate_around_unknown', 'intensity_voxel_layer.enabled',
                'intensity_voxel_layer.min_obstacle_intensity', 'intensity_voxel_layer.max_obstacle_intensity',
                'intensity_voxel_layer.observation_sources', 'intensity_voxel_layer.'+source+'.topic',
                'intensity_voxel_layer.'+source+'.expected_update_rate']
            queries[costmap+'/'+costmap] += [
                'track_unknown_space', 'use_maximum', 'static_layer.enabled', 'static_layer.map_topic',
                'static_layer.map_subscribe_transient_local', 'static_layer.subscribe_to_updates',
                'static_layer.footprint_clearing_enabled', 'intensity_voxel_layer.combination_method',
                'intensity_voxel_layer.footprint_clearing_enabled']
            queries[costmap+'/'+costmap].append('intensity_voxel_layer.require_point_expiry')
    requests = []
    for name, names in queries.items():
        client = node.create_client(GetParameters, '/' + name + '/get_parameters')
        request = GetParameters.Request(names=names)
        requests.append({'node': name, 'kind': 'params', 'names': names, 'client': client,
                         'request': request, 'future': None})
    if mode == 'navigation':
        for name in NAVIGATION_NODES + (() if simulation else ('map_server',)):
            client = node.create_client(GetState, '/' + name + '/get_state')
            requests.append({'node': name, 'kind': 'state', 'client': client,
                             'request': GetState.Request(), 'future': None})
    # Humble Python 不暴露 GID，不能用 /tf 的发布者总数替代逐边来源。辅助进程只订阅 TF。
    probe_directory = tempfile.TemporaryDirectory(prefix='sentry_tf_readiness_')
    probe_output = Path(probe_directory.name) / 'tf.json'
    probe_log_path = Path(probe_directory.name) / 'probe.log'
    probe_log = probe_log_path.open('w')
    probe_process, probe_error = None, None
    try:
        probe = Path(get_package_prefix('sentry_bringup')) / 'lib/sentry_bringup/tf_ownership_probe'
        probe_arguments = [str(probe), str(probe_output), str(duration+15), '--ros-args',
                           '-p', 'use_sim_time:=' + ('true' if simulation else 'false')]
        probe_process = subprocess.Popen(probe_arguments,
            stdout=subprocess.DEVNULL, stderr=probe_log, start_new_session=True)
    except OSError as error:
        probe_error = 'TF 来源采样器未安装或不能启动：' + str(error)

    def stop_probe():
        if probe_process is not None and probe_process.poll() is None:
            probe_process.send_signal(signal.SIGINT)
            deadline = time.monotonic()+3
            while probe_process.poll() is None and time.monotonic() < deadline:
                rclpy.spin_once(node, timeout_sec=.01)
            if probe_process.poll() is None:
                probe_process.kill()
                probe_process.wait(timeout=2)

    start = time.monotonic()
    try:
        while time.monotonic() - start < duration:
            for request in requests:
                if request['future'] is None and request['client'].service_is_ready() and time.monotonic()-start > 0.5:
                    request['future'] = request['client'].call_async(request['request'])
                    request['sent_at'] = time.monotonic()
                    request['futures'] = [request['future']]
                elif (request['future'] is not None and not request['future'].done() and
                      time.monotonic()-request['sent_at'] > 2.0 and len(request['futures']) < 3):
                    # 只重做无副作用的查询，保留原 future；没有应答不代表节点已经退出。
                    request['future'] = request['client'].call_async(request['request'])
                    request['sent_at'] = time.monotonic()
                    request['futures'].append(request['future'])
            rclpy.spin_once(node, timeout_sec=0.02)
        stop_probe()
        now = ros_now()
        result = {'话题': {}, 'TF': {}, '参数': {}, '生命周期': {}, '查询未完成': [], '速度发布者': {}}
        if probe_error:
            result['查询未完成'].append(probe_error)
        elif probe_process.returncode != 0 or not probe_output.is_file():
            result['查询未完成'].append('TF 来源采样失败：' + probe_log_path.read_text(errors='replace')[-2000:])
        else:
            try:
                result['TF'] = json.loads(probe_output.read_text())
            except (OSError, ValueError, KeyError, TypeError) as error:
                result['TF'] = {}
                result['查询未完成'].append('TF 来源证据无法读取：' + str(error))
        for topic in ('/cmd_vel_gated', '/cmd_vel', '/cmd_vel_sim', '/cmd_vel_safe_sim', '/cmd_vel_nav2_result'):
            result['速度发布者'][topic] = sorted(info.node_name for info in node.get_publishers_info_by_topic(topic))
        for topic, sample in samples.items():
            message, times = sample['latest'], sample['times']
            data = {'数量': len(times), '频率': (len(times)-1)/(times[-1]-times[0]) if times[-1] > times[0] else 0.0,
                    '接收年龄': now-times[-1], '测量年龄': now-stamp(message),
                    '发布者数': len(node.get_publishers_info_by_topic(topic)),
                    'frame': message.header.frame_id, '合法': True,
                    '测量戳纳秒': message.header.stamp.sec * 1000000000 + message.header.stamp.nanosec,
                    '回退次数': sample['回退次数'], '推进次数': sample['推进次数']}
            if isinstance(message, (TerrainCloudStatus, TerrainConsumerStatus)):
                data.update(status_data(message))
                data['剩余有效秒'] = message.valid_until.sec + message.valid_until.nanosec * 1e-9 - now
                data['代次'] = message.reset_generation
                if isinstance(message, TerrainConsumerStatus):
                    data['消费年龄'] = now - (message.consumed_at.sec + message.consumed_at.nanosec * 1e-9)
                    data['消费者'] = message.consumer
                else:
                    data['合法'] = message.watermark == message.header.stamp
            elif isinstance(message, (SensorHealth, TfContractStatus)):
                data.update(status_data(message))
                data['连续健康秒'] = now-sample['healthy_since']
                if 'ready_since' in sample:
                    data['连续可用秒'] = now-sample['ready_since']
                if isinstance(message, SensorHealth):
                    data['健康'] = message.healthy and not message.degraded
            elif isinstance(message, BridgeStatus):
                data.update({'串口模式': message.mode == BridgeStatus.MODE_SERIAL,
                             '在线': message.online, '降级': message.degraded, '诊断': message.diagnostic})
            elif isinstance(message, Odometry):
                pose = message.pose.pose
                values = [pose.position.x, pose.position.y, pose.position.z,
                          pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w]
                data['合法'] = all(math.isfinite(v) for v in values) and 0.9 <= math.hypot(*values[3:]) <= 1.1
                data['child_frame'] = message.child_frame_id
                data['合法'] = data['合法'] and message.child_frame_id == 'fake_yaw_base'
            elif isinstance(message, PointCloud2):
                data['点数'] = message.width*message.height
                data['合法'] = ({'x', 'y', 'z', 'intensity'} <= {f.name for f in message.fields} and
                               message.row_step*message.height == len(message.data))
            elif isinstance(message, (OccupancyGrid, Costmap)):
                meta = message.info if isinstance(message, OccupancyGrid) else message.metadata
                width = meta.width if isinstance(message, OccupancyGrid) else meta.size_x
                height = meta.height if isinstance(message, OccupancyGrid) else meta.size_y
                data['尺寸'] = [width, height]
                data['合法'] = (width > 0 and height > 0 and width*height == len(message.data) and
                               finite(meta.resolution) and meta.resolution > 0)
            elif isinstance(message, LaserScan):
                data['合法'] = sum(math.isfinite(v) and message.range_min < v < message.range_max
                                   for v in message.ranges) >= 3
            result['话题'][topic] = data
        for request in requests:
            future = next((future for future in reversed(request.get('futures', []))
                           if future.done() and future.exception() is None), None)
            if future is None or not future.done() or future.exception() is not None:
                result['查询未完成'].append(request['node'] + ':' + request['kind'])
                continue
            response = future.result()
            if request['kind'] == 'state':
                result['生命周期'][request['node']] = response.current_state.id
            else:
                attributes = {1: 'bool_value', 2: 'integer_value', 3: 'double_value', 4: 'string_value',
                              9: 'string_array_value'}
                result['参数'][request['node']] = {
                    name: getattr(value, attributes[value.type]) if value.type in attributes else None
                    for name, value in zip(request['names'], response.values)}
        return result
    finally:
        stop_probe()
        probe_log.close()
        probe_directory.cleanup()
        node.destroy_node()
        rclpy.shutdown()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--mode', choices=('mapping', 'navigation'), default='navigation', help='检查建图或导航入口')
    parser.add_argument('--simulation', action='store_true', help='使用仿真时钟；不要求真实 bridge/静态地图/首轮限速')
    parser.add_argument('--duration', type=float, default=8.0, help='采样秒数，至少 3 秒')
    parser.add_argument('--required-radius', type=float, help='实测完整旋转包络加余量后的最小半径，单位米')
    parser.add_argument('--lidar-mount', choices=('legacy', 'inverted_520'), default='inverted_520')
    parser.add_argument('--startup-held', action='store_true',
                        help='供新车入口使用：要求启动保持仍开启，检查保持下的真实安全条件')
    parser.add_argument('--terrain-validity-mode', choices=('legacy', 'strict'), default='legacy')
    parser.add_argument('--output', type=Path, help='保存完整 JSON 证据')
    args = parser.parse_args()
    if not math.isfinite(args.duration) or args.duration < 3:
        parser.error('采样时间必须为至少 3 秒的有限数')
    if args.required_radius is not None and (not math.isfinite(args.required_radius) or args.required_radius <= 0):
        parser.error('最小半径必须是有限正数')
    snapshot = collect(args.mode, args.simulation, args.duration, args.startup_held)
    checks = evaluate(snapshot, args.mode, args.simulation, args.required_radius, args.lidar_mount,
                      args.startup_held, args.terrain_validity_mode)
    passed = all(check['通过'] for check in checks)
    report = {'模式': args.mode, '仿真': args.simulation, '软件预检通过': passed, '检查': checks,
              '证据': snapshot, '边界': '只证明采样期间的软件接线、配置与新鲜度；不证明实车运动学、地图对齐或停止距离'}
    report = json_safe(report)
    if args.output:
        args.output.parent.mkdir(parents=True, exist_ok=True)
        args.output.write_text(json.dumps(report, ensure_ascii=False, indent=2, allow_nan=False)+'\n')
    for check in report['检查']:
        label = '通过' if check['通过'] else '失败'
        print(f"[{label}] {check['项目']}")
        if not check['通过']:
            print('  ' + json.dumps(check['详情'], ensure_ascii=False))
    print(report['边界'])
    return 0 if passed else 1


if __name__ == '__main__':
    raise SystemExit(main())
