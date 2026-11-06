#!/usr/bin/env python3
"""只读检查首轮平地建图/导航，不发速度、目标、生命周期切换或复位请求。"""

import argparse
import json
import math
from pathlib import Path
import signal
import subprocess
import sys
import tempfile
import time

sys.path.insert(0, str(Path(__file__).resolve().parent))
import health_state_contract as health_contract

from sentry_bringup.readiness_policy import *  # shared pure acceptance rules


def _collect(mode, simulation, duration, startup_held=False, *, settings, use_sim_time=None):
    # Production simulation has the real bridge/static-map contract, but a ROS
    # simulation clock. Do not conflate that clock with ordinary-sim topology.
    use_sim_time = simulation if use_sim_time is None else use_sim_time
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
    from sentry_interfaces.msg import SensorHealth, BridgeStatus, TfContractStatus, HealthState

    rclpy.init(args=[])
    node = Node('sentry_readiness_check', parameter_overrides=[Parameter('use_sim_time', value=use_sim_time)])
    samples, subscriptions = {}, []
    structured_seen = set()
    latched = QoSProfile(depth=100, reliability=ReliabilityPolicy.RELIABLE,
                        durability=DurabilityPolicy.TRANSIENT_LOCAL)

    def ros_now():
        return node.get_clock().now().nanoseconds * 1e-9

    if use_sim_time:
        # /clock 尚未发现时 ROS 时间为 0，不能把 0 到当前仿真时刻算进频率分母。
        clock_deadline = time.monotonic()+settings['clock_timeout_s']
        while ros_now() <= 0.0 and time.monotonic() < clock_deadline:
            rclpy.spin_once(node, timeout_sec=.05)

    def stamp(message):
        return message.header.stamp.sec + message.header.stamp.nanosec * 1e-9

    def status_data(message):
        if isinstance(message, TfContractStatus):
            return {'健康': message.healthy, '缺失': message.missing, '重复': message.duplicate,
                    '过期': message.stale, '源坐标系': message.source_frame,
                    '目标坐标系': message.target_frame, '诊断': message.diagnostic}
        if isinstance(message, SensorHealth):
            return {'健康': message.healthy, '降级': message.degraded, '诊断': message.diagnostic}
        if isinstance(message, BridgeStatus):
            return {'串口模式': message.mode == BridgeStatus.MODE_SERIAL, '桥接模式': message.mode,
                    '在线': message.online, '降级': message.degraded, '诊断': message.diagnostic}
        return {}

    def structured_data(topic, now):
        companion = topic + '/state'
        sample = samples.get(companion)
        publishers = len(node.get_publishers_info_by_topic(companion))
        if publishers or sample:
            structured_seen.add(topic)
        if topic not in structured_seen:
            return None
        if not sample:
            return {'合法': False, '发布者数': publishers, '数量': 0}
        message, times = sample['latest'], sample['times']
        data = {name: getattr(message, name) for name in health_contract.FIELDS}
        data.update({'合法': True, '发布者数': publishers, '数量': len(times),
                     '频率': (len(times)-1)/(times[-1]-times[0]) if times[-1] > times[0] else 0.0,
                     '接收年龄': now-times[-1], '测量年龄': now-stamp(message),
                     '回退次数': sample['回退次数'], 'detail': message.detail})
        return data

    def enriched_status(topic, now):
        data = status_data(samples.get(topic, {}).get('latest'))
        structured = structured_data(topic, now)
        if structured is not None:
            data['结构状态'] = structured
        return data

    def update_continuity(now):
        structured_data('/sentry_bridge/status', now)
        for topic in ('/sensor/mid360/health', '/localization/status'):
            sample = samples.get(topic)
            data = enriched_status(topic, now)
            if sample and '结构状态' in data:
                state = health_contract.compatible_state(data, health_contract.COMPANIONS[topic], settings['topics'][topic])
                if state is None or not state['healthy']:
                    sample['healthy_since'] = now
        adapter = samples.get('/sentry_frame_adapter/status', {})
        gate = samples.get('/safety_gate/status', {})
        adapter_data = enriched_status('/sentry_frame_adapter/status', now)
        for current, state in ((adapter, adapter_readiness(adapter_data, settings)),
                               (gate, gate_readiness(enriched_status('/safety_gate/status', now),
                                                     adapter_data, startup_held, settings))):
            if current:
                current.setdefault('ready_since', now)
                if state is None:
                    current['ready_since'] = now

    def observe(topic, message):
        now = ros_now()
        if use_sim_time and now <= 0.0:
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
        if isinstance(message, (SensorHealth, TfContractStatus, HealthState)):
            update_continuity(now)

    specifications = [(name, SensorHealth, 10) for name in
                      ('/sensor/mid360/health', '/localization/status', '/safety_gate/status')]
    specifications += [(name + '/state', HealthState, 10) for name in health_contract.COMPANIONS]
    specifications += [('/odom', Odometry, qos_profile_sensor_data),
                       ('/sentry_frame_adapter/status', TfContractStatus, 10),
                       ('/terrain_map', PointCloud2, qos_profile_sensor_data),
                       ('/terrain_map_ext', PointCloud2, qos_profile_sensor_data),
                       ('/map', OccupancyGrid, latched),
                       ('/mapping/scan', LaserScan, qos_profile_sensor_data),
                       ('/sentry_bridge/status', BridgeStatus, 10),
                       ('/local_costmap/costmap_raw', Costmap, latched),
                       ('/global_costmap/costmap_raw', Costmap, latched)]
    for name, kind, qos in specifications:
        def callback_for(topic):
            # 保持单参数回调，兼容本机 Humble 的 rclpy 接口。
            return lambda message: observe(topic, message)
        subscriptions.append(node.create_subscription(kind, name, callback_for(name), qos))
    queries = {
        'loam_interface': ['base_frame', 'lidar_frame'],
        'terrain_analysis': ['vehicleHeight'],
        'terrain_analysis_ext': ['vehicleHeight', 'localTerrainMapTimeout'],
    }
    if mode == 'mapping':
        queries['slam_toolbox'] = ['base_frame', 'transform_publish_period', 'use_scan_matching',
                                  'do_loop_closing', 'minimum_travel_distance', 'minimum_time_interval']
    else:
        queries.update({
            'safety_gate': ['enabled', 'startup_inhibit', 'require_sensor_health', 'require_localization_status',
                            'require_frame_status', 'require_bridge_status', 'require_terrain',
                            'terrain_timeout_s', 'max_planar_speed_mps', 'max_angular_speed_radps'],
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
        probe_arguments = [str(probe), str(probe_output), str(duration+settings['probe_extra_s']), '--ros-args',
                           '-p', 'use_sim_time:=' + ('true' if use_sim_time else 'false')]
        probe_process = subprocess.Popen(probe_arguments,
            stdout=subprocess.DEVNULL, stderr=probe_log, start_new_session=True)
    except OSError as error:
        probe_error = 'TF 来源采样器未安装或不能启动：' + str(error)

    def stop_probe():
        if probe_process is not None and probe_process.poll() is None:
            probe_process.send_signal(signal.SIGINT)
            deadline = time.monotonic()+settings['probe_stop_s']
            while probe_process.poll() is None and time.monotonic() < deadline:
                rclpy.spin_once(node, timeout_sec=.01)
            if probe_process.poll() is None:
                probe_process.kill()
                probe_process.wait(timeout=settings['probe_kill_wait_s'])

    start = time.monotonic()
    pending=None
    query_aborted=False
    try:
        while time.monotonic() - start < duration:
            if pending is not None:
                if pending['future'].done():pending=None
                elif time.monotonic()-pending['sent_at']>settings['query_timeout_s']:
                    # A local timeout does not cancel the server's request.
                    # Stop issuing queries for this observation, never resend.
                    query_aborted=True
            if pending is None and not query_aborted and time.monotonic()-start>settings['query_start_delay_s']:
                for request in requests:
                    if request['future'] is None and request['client'].service_is_ready():
                        request['future']=request['client'].call_async(request['request'])
                        request['sent_at']=time.monotonic()
                        request['futures']=[request['future']]
                        pending=request
                        break
            rclpy.spin_once(node, timeout_sec=0.02)
            update_continuity(ros_now())
        stop_probe()
        now = ros_now()
        result = {'话题': {}, 'TF': {}, '参数': {}, '生命周期': {}, '查询未完成': [], '速度发布者': {}}
        if query_aborted:result['查询未完成'].append('参数请求超时；本次已停止主动查询，不重发未决请求')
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
            if isinstance(message, HealthState):
                continue  # Included beside its legacy topic, with its own timing checks.
            data = {'数量': len(times), '频率': (len(times)-1)/(times[-1]-times[0]) if times[-1] > times[0] else 0.0,
                    '接收年龄': now-times[-1], '测量年龄': now-stamp(message),
                    '发布者数': len(node.get_publishers_info_by_topic(topic)),
                    'frame': message.header.frame_id, '合法': True,
                    '回退次数': sample['回退次数'], '推进次数': sample['推进次数']}
            if isinstance(message, (SensorHealth, TfContractStatus)):
                data.update(status_data(message))
                data['连续健康秒'] = now-sample['healthy_since']
                if 'ready_since' in sample:
                    data['连续可用秒'] = now-sample['ready_since']
                if isinstance(message, SensorHealth):
                    data['健康'] = message.healthy and not message.degraded
            elif isinstance(message, BridgeStatus):
                data.update(status_data(message))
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
                                   for v in message.ranges) >= settings['mapping_min_ranges']
            if topic in health_contract.COMPANIONS:
                structured = structured_data(topic, now)
                if structured is not None:
                    data['结构状态'] = structured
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


def collect(mode, simulation, duration, startup_held=False, *, settings, use_sim_time=None):
    from sentry_config.query_lease import acquire,release
    lease=acquire(timeout=min(settings['lease_timeout_s'],duration))
    if lease is None:
        return {'查询未完成':['参数采集被同域其它取证占用；本次未叠加查询']}
    try:
        return _collect(mode, simulation, duration, startup_held, settings=settings,
                        use_sim_time=use_sim_time)
    finally:
        release(lease)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--mode', choices=('mapping', 'navigation'), help='可选一致性断言；默认从 bundle 入口取得')
    parser.add_argument('--simulation', action='store_true', default=None,
                        help='可选普通仿真入口断言；时钟/bridge/地图要求均从 bundle 取得')
    parser.add_argument('--bundle', type=Path, required=True, help='本次冻结 bundle；判据与数值预期不从活动 YAML 或节点回读推断')
    parser.add_argument('--duration', type=float, default=None, help='兼容参数；如给出须等于 bundle 中采样窗口')
    parser.add_argument('--required-radius', type=float, help='实测完整旋转包络加余量后的最小半径，单位米')
    parser.add_argument('--lidar-mount', choices=('legacy', 'inverted_520'), help='可选安装一致性断言，默认来自 bundle')
    parser.add_argument('--startup-held', action='store_true',
                        help='供新车入口使用：要求启动保持仍开启，检查保持下的真实安全条件')
    parser.add_argument('--output', type=Path, help='保存完整 JSON 证据')
    args = parser.parse_args()
    from sentry_config.plan import load_bundle
    from sentry_config.application import frozen_settings
    from sentry_bringup.entry import validate_entry
    plan = load_bundle(args.bundle)
    validate_entry(plan, inspect=True)
    settings = frozen_settings(plan)['readiness']
    duration = settings['sample_window_s']
    if args.duration is not None and args.duration != duration:
        parser.error('采样窗口必须来自本次 bundle，不能在预检时另行覆盖')
    request = plan.document['request']
    entry = request['entry']
    if entry == 'standalone_frame':
        parser.error('standalone_frame 没有完整导航/建图预检契约')
    expected_mode = 'mapping' if entry == 'first_trial/mapping' else 'navigation'
    expected_simulation = entry == 'simulation'
    use_sim_time = entry in ('simulation', 'production_sim')
    if ((args.mode is not None and args.mode != expected_mode) or
            (args.simulation is not None and args.simulation != expected_simulation)):
        parser.error('预检模式与 bundle 入口不匹配')
    if ((args.lidar_mount is not None and args.lidar_mount != request['mount']) or
            (args.required_radius is not None and args.required_radius != request['robot_radius'])):
        parser.error('安装/半径预检请求与 bundle 不匹配')
    args.mode, args.simulation = expected_mode, expected_simulation
    args.required_radius, args.lidar_mount = request['robot_radius'], request['mount']
    expected_parameters, expected_mount = expectations(plan)
    snapshot = collect(args.mode, args.simulation, duration, args.startup_held, settings=settings,
                       use_sim_time=use_sim_time)
    checks = evaluate(snapshot, args.mode, args.simulation, args.required_radius, args.lidar_mount,
                      args.startup_held, expected_parameters=expected_parameters,
                      settings=settings, expected_mount=expected_mount,
                      velocity_topics=('/cmd_vel_sim', '/cmd_vel_safe_sim') if use_sim_time else None)
    passed = all(check['通过'] for check in checks)
    report = {'bundle': str(args.bundle.absolute()), '预算': settings, '仿真时钟': use_sim_time,
              '模式': args.mode, '仿真': args.simulation, '软件预检通过': passed, '检查': checks,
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
