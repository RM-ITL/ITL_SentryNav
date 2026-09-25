#!/usr/bin/env python3
"""Controlled real-bag obstacle experiment; never starts a driver, bridge or controller.

capture freezes one Point-LIO execution (coarse/fine clouds, pose and status).
compare sends those exact bytes through LOAM, both terrain nodes and a real Nav2
costmap. Staged delivery isolates geometry/expiry from DDS scheduling; wall-time
latency and target-NUC performance require separate production measurements.
"""
import argparse
import collections
import hashlib
import json
import math
import os
from pathlib import Path
import signal
import sqlite3
import subprocess
import time

import numpy as np
import yaml

ROOT = Path(__file__).resolve().parents[1]
TYPES = {
    '/cloud_registered': 'sensor_msgs/msg/PointCloud2',
    '/cloud_registered_obstacles': 'sensor_msgs/msg/PointCloud2',
    '/aft_mapped_to_init': 'nav_msgs/msg/Odometry',
    '/obstacle_cloud_status': 'sentry_interfaces/msg/ObstacleCloudStatus',
}


def ns(stamp):
    return stamp.sec * 1000000000 + stamp.nanosec


def digest(path):
    h = hashlib.sha256()
    with path.open('rb') as f:
        for block in iter(lambda: f.read(1048576), b''):
            h.update(block)
    return h.hexdigest()


def cloud_array(msg):
    sizes = {1: 'i1', 2: 'u1', 3: 'i2', 4: 'u2', 5: 'i4', 6: 'u4', 7: 'f4', 8: 'f8'}
    endian = '>' if msg.is_bigendian else '<'
    dtype = np.dtype({'names': [f.name for f in msg.fields],
                      'formats': [endian + sizes[f.datatype] for f in msg.fields],
                      'offsets': [f.offset for f in msg.fields], 'itemsize': msg.point_step})
    return np.concatenate([np.frombuffer(msg.data, dtype=dtype, count=msg.width,
                                        offset=row * msg.row_step) for row in range(msg.height)])


class Experiment:
    def __init__(self, args):
        import rclpy
        from rosgraph_msgs.msg import Clock
        from rclpy.parameter import Parameter
        rclpy.init()
        self.rclpy = rclpy
        self.node = rclpy.create_node('near_cloud_experiment', parameter_overrides=[
            Parameter('use_sim_time', value=True)])
        self.clock = self.node.create_publisher(Clock, '/clock', 10)
        self.now = 0
        self.args = args
        self.children = []
        self.files = []
        self.owned_prefixes = {}
        self.costmap_lifecycle_client = None
        self.costmap_lifecycle_state = 0

    def tick(self, stamp):
        from rosgraph_msgs.msg import Clock
        if stamp < self.now:
            raise RuntimeError('experiment clock would move backwards')
        self.now = int(stamp)
        clock = Clock()
        clock.clock.sec, clock.clock.nanosec = divmod(self.now, 1000000000)
        self.clock.publish(clock)

    def spin(self, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            for process, name in self.children:
                if process.poll() is not None:
                    raise RuntimeError(f'{name} exited early: {process.returncode}')
            self.rclpy.spin_once(self.node, timeout_sec=min(0.005, max(0., end-time.monotonic())))

    def wait(self, predicate, label, timeout=5.):
        end = time.monotonic() + timeout
        while not predicate():
            if time.monotonic() >= end:
                graph = {}
                for topic, _ in self.node.get_topic_names_and_types():
                    if 'cloud' in topic or 'scan' in topic:
                        graph[topic] = {
                            'publishers': [i.node_name for i in self.node.get_publishers_info_by_topic(topic)],
                            'subscribers': [i.node_name for i in self.node.get_subscriptions_info_by_topic(topic)]}
                (self.args.output / 'timeout_graph.json').write_text(json.dumps(graph, indent=2))
                raise RuntimeError('timeout: ' + label)
            self.spin(0.005)

    def start(self, package, executable, name, params, remaps=()):
        from ament_index_python.packages import get_package_prefix
        prefix = Path(get_package_prefix(package))
        if package in ('point_lio', 'terrain_analysis', 'terrain_analysis_ext',
                       'loam_interface', 'sentry_localization'):
            if not prefix.is_relative_to(ROOT / 'install'):
                raise RuntimeError(f'wrong overlay for {package}: {prefix}')
        binary = prefix / 'lib' / package / executable
        config = self.args.output / (name + '.yaml')
        config.write_text(yaml.safe_dump({'/**': {'ros__parameters': params}}))
        log = (self.args.output / (name + '.log')).open('w')
        self.files.append(log)
        env = dict(os.environ, OMP_NUM_THREADS='1', OMP_THREAD_LIMIT='1', OMP_DYNAMIC='FALSE')
        command = [str(binary), '--ros-args', '--params-file', str(config)]
        for remap in remaps:
            command.extend(['-r', remap])
        child = subprocess.Popen(command, stdout=log, stderr=log, env=env, start_new_session=True)
        self.children.append((child, name))
        self.owned_prefixes[name] = {'binary': str(binary), 'sha256': digest(binary),
                                     'params_sha256': digest(config)}
        return child

    def close(self):
        for process, name in self.children:
            try:
                libraries = {line.split()[-1] for line in Path(f'/proc/{process.pid}/maps').read_text().splitlines()
                             if '/lib' in line and '.so' in line and str(ROOT) in line}
                self.owned_prefixes[name]['loaded_workspace_libraries'] = {
                    p: digest(Path(p)) for p in sorted(libraries) if Path(p).is_file()}
            except OSError:
                pass
        cleanup_errors = []
        if self.costmap_lifecycle_client is not None and self.costmap_lifecycle_state:
            from lifecycle_msgs.srv import ChangeState
            transitions = (4,2) if self.costmap_lifecycle_state == 3 else (2,)
            for transition in transitions:
                try:
                    request = ChangeState.Request()
                    request.transition.id = transition
                    future = self.costmap_lifecycle_client.call_async(request)
                    self.wait(future.done,'costmap lifecycle teardown',5.)
                    if not future.result().success:
                        raise RuntimeError(f'costmap teardown transition {transition} rejected')
                except Exception as error:
                    cleanup_errors.append(str(error))
                    break
        for process, name in reversed(self.children):
            if process.poll() is None:
                os.killpg(process.pid, signal.SIGINT)
            try:
                process.wait(timeout=5)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid, signal.SIGKILL)
                process.wait(timeout=5)
            self.owned_prefixes[name]['returncode'] = process.returncode
            if process.returncode not in (0, -signal.SIGINT):
                cleanup_errors.append(f'{name} exited {process.returncode}')
        for f in self.files:
            f.close()
        (self.args.output / 'binaries.json').write_text(json.dumps(self.owned_prefixes, indent=2))
        self.node.destroy_node()
        self.rclpy.shutdown()
        (self.args.output/'cleanup.json').write_text(json.dumps({'errors':cleanup_errors},indent=2))
        if cleanup_errors:
            raise RuntimeError('experiment cleanup failed: ' + '; '.join(cleanup_errors))


def capture(args, exp):
    from rclpy.qos import qos_profile_sensor_data
    from rclpy.serialization import deserialize_message, serialize_message
    from rosidl_runtime_py.utilities import get_message
    from livox_ros_driver2.msg import CustomMsg
    from sensor_msgs.msg import Imu
    bag_meta = yaml.safe_load((args.bag / 'metadata.yaml').read_text())['rosbag2_bagfile_information']
    shards = [args.bag / p for p in bag_meta['relative_file_paths']]
    if set(shards) != set(args.bag.glob('*.db3')) or any(not p.is_file() for p in shards):
        raise RuntimeError('bag shard set differs from metadata')
    source = {str(p): digest(p) for p in shards}
    config_root = ROOT / 'src/sentry_localization/config'
    params = yaml.safe_load((config_root / 'point_lio_mid360.yaml').read_text())['/**']['ros__parameters']
    overlay = yaml.safe_load((config_root / 'self_filter_chassis_520.yaml').read_text())['/**']['ros__parameters']
    params['preprocess'].update(overlay['preprocess'])
    params['common'].update(lid_topic='/experiment/lidar', imu_topic='/experiment/imu')
    params['publish'].update(tf_send_en=False, path_en=False)
    params['pcd_save']['pcd_save_en'] = False
    params.setdefault('debug', {}).update(trace_lio_input=True, trace_lio_consumption=True,
                                          obstacle_rays=args.ray_origins)
    params.setdefault('obstacle_cloud', {})['enabled'] = True
    params['use_sim_time'] = True
    db = sqlite3.connect(args.output / 'capture.sqlite3')
    db.execute('create table messages(topic text, stamp integer, received_clock integer, data blob)')
    counts = collections.Counter()
    serialized_outputs = []
    def receive(topic, message):
        # Defer SQLite I/O until all input has been consumed. Synchronous disk
        # writes inside this callback can starve the next real trajectory anchor.
        serialized_outputs.append((topic, ns(message.header.stamp), exp.now, serialize_message(message)))
        counts[topic] += 1
    capture_types = dict(TYPES)
    if args.ray_origins:
        capture_types['/cloud_registered_obstacle_rays'] = 'sensor_msgs/msg/PointCloud2'
    for topic, typename in capture_types.items():
        exp.node.create_subscription(get_message(typename), topic,
                                     lambda m, t=topic: receive(t, m), 100)
    pubs = {'/sensor/mid360/lidar': exp.node.create_publisher(CustomMsg, '/experiment/lidar', qos_profile_sensor_data),
            '/sensor/mid360/imu': exp.node.create_publisher(Imu, '/experiment/imu', qos_profile_sensor_data)}
    exp.start('point_lio', 'pointlio_mapping', 'pointlio', params)
    exp.wait(lambda: all(p.get_subscription_count() for p in pubs.values()), 'LIO input discovery')
    exp.spin(0.6)
    log_path = args.output / 'pointlio.log'
    trace = collections.Counter()
    offset = 0
    tail = b''
    def acknowledged(key, count):
        nonlocal offset, tail
        with log_path.open('rb') as f:
            f.seek(offset)
            lines = (tail + f.read()).split(b'\n')
            offset = f.tell()
        tail = lines.pop()
        for line in lines:
            for kind in ('IMU_INPUT', 'INPUT', 'FRAME_DONE'):
                if ('LIO_' + kind + ' ').encode() in line:
                    trace[kind] += 1
        return trace[key] >= count
    sent = collections.Counter()
    pending = collections.deque()
    first = None
    start = time.monotonic()
    report = start
    try:
        for shard in shards:
            with sqlite3.connect(f'file:{shard}?mode=ro', uri=True) as source_db:
                topics = {i: name for i, name in source_db.execute('select id,name from topics') if name in pubs}
                ids = ','.join(map(str, topics))
                if len(topics) != 2:
                    raise RuntimeError('validated MID360 topics missing')
                for stamp, topic_id, data in source_db.execute(
                        f'select timestamp,topic_id,data from messages where topic_id in ({ids}) order by timestamp'):
                    if first is None:
                        first = stamp
                    elapsed = (stamp - first) / 1e9
                    if elapsed > args.duration + 0.4:
                        break
                    while time.monotonic() - start < elapsed:
                        exp.rclpy.spin_once(exp.node, timeout_sec=0.002)
                    exp.tick(stamp)
                    topic = topics[topic_id]
                    if topic.endswith('/lidar'):
                        msg = deserialize_message(data, CustomMsg)
                        pending.append((int(msg.timebase) + max(p.offset_time for p in msg.points), msg))
                    else:
                        msg = deserialize_message(data, Imu)
                        pubs[topic].publish(msg)
                        sent['IMU_INPUT'] += 1
                        if sent['IMU_INPUT'] % 4 == 0:
                            exp.wait(lambda: acknowledged('IMU_INPUT', sent['IMU_INPUT']), 'IMU acknowledgement')
                        while pending and ns(msg.header.stamp) >= pending[0][0] + 20000000:
                            exp.wait(lambda: acknowledged('IMU_INPUT', sent['IMU_INPUT']), 'IMU batch acknowledgement')
                            exp.spin(0.02)
                            pubs['/sensor/mid360/lidar'].publish(pending.popleft()[1])
                            sent['INPUT'] += 1
                            exp.wait(lambda: acknowledged('INPUT', sent['INPUT']), 'LIO input acknowledgement')
                    if time.monotonic() - report > 15:
                        print(json.dumps({'phase': 'capture', 'seconds': round(elapsed, 2), 'outputs': dict(counts)}), flush=True)
                        report = time.monotonic()
                else:
                    continue
                break
        exp.wait(lambda: acknowledged('IMU_INPUT', sent['IMU_INPUT']), 'final IMU acknowledgement')
        exp.wait(lambda: acknowledged('FRAME_DONE', sent['INPUT']), 'frame completion')
        exp.spin(0.5)
        if not all(counts[t] for t in capture_types):
            raise RuntimeError('capture is missing required output')
        db.executemany('insert into messages values(?,?,?,?)', serialized_outputs)
        db.execute('create index topic_stamp on messages(topic,stamp)')
        db.commit()
        summary = {'bag_shards': source, 'first_receipt_ns': first, 'duration_s': args.duration,
                   'counts': dict(counts), 'sent': dict(sent), 'trace': dict(trace),
                   'pending_terminal_lidar': len(pending), 'capture_contract': 'OMP1; IMU lead 20ms; input lockstep; validated sensor messages'}
        (args.output / 'summary.json').write_text(json.dumps(summary, indent=2))
        print(json.dumps(summary), flush=True)
    finally:
        if db.in_transaction:
            db.commit()
        elif serialized_outputs and not db.execute('select count(*) from messages').fetchone()[0]:
            db.executemany('insert into messages values(?,?,?,?)', serialized_outputs)
            db.commit()
        db.close()


def compare(args, exp):
    from rclpy.serialization import deserialize_message
    from rclpy.qos import qos_profile_sensor_data, QoSProfile, DurabilityPolicy
    from rosidl_runtime_py.utilities import get_message
    from sensor_msgs.msg import PointCloud2
    from nav_msgs.msg import Odometry, OccupancyGrid
    from sentry_interfaces.msg import TerrainCloudStatus, TerrainConsumerStatus
    from lifecycle_msgs.srv import ChangeState
    from nav2_msgs.srv import GetCostmap
    import xacro

    capture_meta = json.loads((args.source / 'summary.json').read_text())
    start_ns = capture_meta['first_receipt_ns'] + int(args.start * 1e9)
    end_ns = start_ns + int(args.duration * 1e9)
    db = sqlite3.connect(f'file:{args.source / "capture.sqlite3"}?mode=ro', uri=True)
    data = collections.defaultdict(dict)
    statuses = {}
    for topic, stamp, payload in db.execute('select topic,stamp,data from messages order by rowid'):
        if topic == '/obstacle_cloud_status':
            msg = deserialize_message(payload, get_message(TYPES[topic]))
            # Liveness records must not overwrite a source-frame terminal result.
            if msg.diagnostic != 'output_stale':
                statuses[ns(msg.interval_end)] = (stamp, payload)
        else:
            if stamp in data[topic]:
                raise RuntimeError(f'duplicate capture stamp: {topic} {stamp}')
            data[topic][stamp] = payload
    db.close()
    stamps = sorted(s for s in data['/cloud_registered'] if start_ns <= s <= end_ns)
    if not stamps:
        raise RuntimeError('empty comparison window')
    exp.tick(stamps[0])
    config = yaml.safe_load((ROOT / 'src/sisyphus_nav/config/nav2_params_terrain_static.yaml').read_text())
    pubs = {t: exp.node.create_publisher(get_message(typ), t, 20) for t, typ in TYPES.items()}
    observed = collections.defaultdict(dict)
    def cloud_cb(key, msg):
        observed[key][ns(msg.header.stamp)] = msg
    for topic in ('registered_scan', 'registered_scan_obstacles', 'terrain_map', 'terrain_map_ext',
                  'terrain_map_diag', 'terrain_map_ext_diag', 'terrain_candidates',
                  'terrain_obstacles_shadow'):
        exp.node.create_subscription(PointCloud2, '/' + topic, lambda m,t=topic: cloud_cb(t,m), 20)
    for topic in ('terrain_map_status', 'terrain_map_ext_status'):
        exp.node.create_subscription(TerrainCloudStatus, '/' + topic, lambda m,t=topic: cloud_cb(t,m), 100)
    exp.node.create_subscription(Odometry, '/odom', lambda m: cloud_cb('odom',m), qos_profile_sensor_data)
    exp.node.create_subscription(Odometry, '/lidar_odometry', lambda m: cloud_cb('lidar_odometry',m), 20)
    grids = []
    published_grids = []
    grid_usability = {}
    exp.node.create_subscription(OccupancyGrid, '/costmap/costmap', published_grids.append,
                                 QoSProfile(depth=20, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    consumers = []
    exp.node.create_subscription(TerrainConsumerStatus, '/experiment/consumer', consumers.append, 100)
    urdf = xacro.process_file(str(ROOT / 'src/sentry_description/urdf/sentry.urdf.xacro'),
                              mappings={'lidar_mount': 'inverted_520'}).toxml()
    exp.start('robot_state_publisher', 'robot_state_publisher', 'rsp', {'use_sim_time': True, 'robot_description': urdf})
    exp.start('sentry_localization', 'pose_adapter_node', 'pose_adapter',
              {'use_sim_time': True, 'lio_body_frame': 'mid360_imu_frame', 'z_offset': 0.2})
    loam = config['loam_interface']['ros__parameters']
    loam['use_sim_time'] = True
    exp.start('loam_interface', 'loam_interface_node', 'loam', loam)
    strict = args.mode != 'legacy'
    fine = args.mode in ('representative', 'spatial', 'temporal')
    for package, executable in [('terrain_analysis', 'terrainAnalysis'), ('terrain_analysis_ext', 'terrainAnalysisExt')]:
        params = config[package]['ros__parameters']
        params.update(use_sim_time=True, strict_validity=strict,
                      obstacle_cloud_mode='filtered' if fine else ('shadow' if args.mode == 'shadow' else 'legacy'),
                      obstacle_support_mode=args.mode if fine else 'off',
                      mask_unknown_ground=args.mask_unknown_ground)
        exp.start(package, executable, package, params)
    cost = config['local_costmap']['local_costmap']['ros__parameters']
    # Isolate actual dynamic lethal cells. Static-map policy/inflation are not
    # under test, and a replay estimator need not align with the recorded map.
    cost.update(use_sim_time=True, plugins=['intensity_voxel_layer'], track_unknown_space=False,
                publish_frequency=10.0, update_frequency=10.0, always_send_full_costmap=True)
    cost.pop('static_layer', None)
    cost.pop('inflation_layer', None)
    layer = cost['intensity_voxel_layer']
    layer.update(track_unknown_space=False, require_point_expiry=strict,
                 allow_partial_terrain=args.mask_unknown_ground,
                 terrain_status_topic='/terrain_map_status', consumer_status_topic='/experiment/consumer')
    exp.start('nav2_costmap_2d', 'nav2_costmap_2d', 'costmap', cost)
    exp.wait(lambda: all(p.get_subscription_count() for t, p in pubs.items()
                         if t != '/obstacle_cloud_status' or fine or args.mode == 'shadow') and
             pubs['/aft_mapped_to_init'].get_subscription_count() >= 2, 'downstream source discovery')
    exp.spin(1.0)
    client = exp.node.create_client(ChangeState, '/costmap/costmap/change_state')
    exp.costmap_lifecycle_client = client
    exp.wait(client.service_is_ready, 'costmap lifecycle')
    # Configure creates the TF listener. Publish the first pose afterwards so
    # its volatile dynamic TF is not lost before activation subscribes.
    first = stamps[0]
    for transition in (1, 3):
        if transition == 3:
            exp.tick(first)
            pubs['/aft_mapped_to_init'].publish(deserialize_message(data['/aft_mapped_to_init'][first], Odometry))
            exp.wait(lambda: first in observed['odom'] and first in observed['lidar_odometry'], 'first adapted pose')
            exp.spin(0.15)
        request = ChangeState.Request()
        request.transition.id = transition
        future = client.call_async(request)
        exp.wait(future.done, 'costmap lifecycle transition', 10.)
        if not future.result().success:
            raise RuntimeError('costmap lifecycle rejected transition')
        exp.costmap_lifecycle_state = transition
    costmap_client = exp.node.create_client(GetCostmap, '/costmap/get_costmap')
    exp.wait(costmap_client.service_is_ready, 'costmap snapshot service')
    exp.spin(0.5)
    records = []
    near_clouds = []
    next_report = time.monotonic()
    for index, stamp in enumerate(stamps):
        exp.tick(stamp)
        if index:
            pubs['/aft_mapped_to_init'].publish(deserialize_message(data['/aft_mapped_to_init'][stamp], Odometry))
            exp.wait(lambda: stamp in observed['odom'] and stamp in observed['lidar_odometry'], 'adapted pose')
        paired = statuses.get(stamp)
        if paired:
            fine_stamp, status_data = paired
            fine_payload = data['/cloud_registered_obstacles'].get(fine_stamp)
            if fine_payload:
                fine_message = deserialize_message(fine_payload, PointCloud2)
                # Identical pre-delivery retries isolate geometry from the
                # best-effort terrain reader's large-message transport loss.
                # The primary processing watermark is emitted exactly once.
                for _ in range(3):
                    pubs['/cloud_registered_obstacles'].publish(fine_message)
                    exp.spin(0.025)
                exp.wait(lambda: fine_stamp in observed['registered_scan_obstacles'], 'LOAM fine cloud')
            pubs['/obstacle_cloud_status'].publish(deserialize_message(status_data, get_message(TYPES['/obstacle_cloud_status'])))
            exp.spin(0.015)
        pubs['/cloud_registered'].publish(deserialize_message(data['/cloud_registered'][stamp], PointCloud2))
        exp.wait(lambda: stamp in observed['terrain_map_status'] and stamp in observed['terrain_map_ext_status'],
                 'paired terrain statuses', 3.)
        if strict:
            exp.wait(lambda: any(ns(c.header.stamp)==stamp and ns(c.consumed_at)==stamp for c in consumers),
                     'costmap consumption of current source',3.)
        else:
            exp.spin(.12)
        future = costmap_client.call_async(GetCostmap.Request())
        exp.wait(future.done,'costmap snapshot after consumption',3.)
        snapshot = future.result().map
        if ns(snapshot.header.stamp) != stamp:
            raise RuntimeError('costmap snapshot not at current experiment clock')
        grid = OccupancyGrid()
        grid.header = snapshot.header
        grid.info.origin = snapshot.metadata.origin
        grid.info.resolution = snapshot.metadata.resolution
        grid.info.width,grid.info.height = snapshot.metadata.size_x,snapshot.metadata.size_y
        grid.data = [100 if c==254 else (-1 if c==255 else 0) for c in snapshot.data]
        grids.append(grid)
        matching = [c for c in consumers if ns(c.header.stamp)==stamp and ns(c.consumed_at)==stamp]
        grid_usability[stamp] = bool(matching and matching[-1].usable) if strict else True
        pose = observed['odom'][stamp].pose.pose.position
        lidar_pose = observed['lidar_odometry'][stamp].pose.pose.position
        row = {'stamp': stamp, 'relative_s': (stamp-capture_meta['first_receipt_ns'])/1e9,
               'robot': [pose.x, pose.y], 'lidar_pose': [lidar_pose.x,lidar_pose.y,lidar_pose.z],
               'fine_source_paired': paired is not None}
        for key, source_stamp in [('registered_scan', stamp),
                                  ('registered_scan_obstacles', paired[0] if paired else -1)]:
            source_cloud = observed[key].get(source_stamp)
            if source_cloud is not None:
                array = cloud_array(source_cloud)
                if args.save_input_every and index % args.save_input_every == 0:
                    np.savez_compressed(args.output / f'input_{index:04d}_{key}.npz', points=array)
                radius = np.hypot(array['x']-pose.x, array['y']-pose.y)
                near = (radius > .65) & (radius < 1.7) & (array['z'] < .20)
                row[key] = {'points':len(array),
                            'ground_band_points_within_5m':int(((np.abs(array['z']) <= .04) & (radius <= 5)).sum()),
                            'near_low_z_quantiles':np.quantile(array['z'][near],[.1,.5,.9]).tolist() if near.any() else []}
        for topic in ('terrain_map', 'terrain_map_ext'):
            status = observed[topic + '_status'][stamp]
            row[topic] = {'valid': status.output_valid, 'ground_valid': status.ground_valid,
                          'partial': status.partial_output, 'unknown_bounds': list(status.unknown_bounds),
                          'reason': status.diagnostic, 'points': status.output_points,
                          'unexplained': status.unexplained_points,
                          'cells': status.ground_cells_with_points, 'valid_cells': status.ground_cells_valid,
                          'valid_for_s': (ns(status.valid_until)-stamp)/1e9}
            message = observed[topic].get(stamp)
            if message:
                points = cloud_array(message)
                radius = np.hypot(points['x']-pose.x, points['y']-pose.y)
                mask = (radius >= .4) & (radius <= .65) & (points['intensity'] >= .05) & (points['intensity'] <= .65)
                row[topic]['near_obstacle_points'] = int(mask.sum())
                if topic == 'terrain_map':
                    near_clouds.append({'stamp': stamp, 'xyz_height': np.column_stack([
                        points[k][mask] for k in ('x','y','z','intensity')]).tolist()})
        for topic in ('terrain_obstacles_shadow', 'terrain_map_diag', 'terrain_candidates'):
            message = observed[topic].get(stamp)
            if message is not None:
                points = cloud_array(message)
                row[topic] = {'points': len(points), 'diagnostic_only': True}
                if args.save_input_every and index % args.save_input_every == 0:
                    np.savez_compressed(args.output / f'diagnostic_{index:04d}_{topic}.npz', points=points)
        records.append(row)
        if time.monotonic() >= next_report:
            progress = {topic:{key:value for key,value in row[topic].items() if key != 'unknown_bounds'}
                        for topic in ('terrain_map','terrain_map_ext')}
            print(json.dumps({'phase': args.mode, 'frame': index, 'total': len(stamps),
                              'local': progress['terrain_map'], 'ext': progress['terrain_map_ext']}), flush=True)
            next_report = time.monotonic() + 15
    grid_rows = []
    pose_stamps = np.array(sorted(observed['odom']), dtype=np.int64)
    for grid in grids:
        stamp = ns(grid.header.stamp)
        i = int(np.searchsorted(pose_stamps, stamp, side='right')) - 1
        if i < 0 or stamp-pose_stamps[i] > 300000000:
            continue
        pose = observed['odom'][int(pose_stamps[i])].pose.pose.position
        cells = np.asarray(grid.data).reshape(grid.info.height, grid.info.width)
        ys, xs = np.where(cells == 100)
        x = grid.info.origin.position.x + (xs+.5)*grid.info.resolution
        y = grid.info.origin.position.y + (ys+.5)*grid.info.resolution
        radius = np.hypot(x-pose.x, y-pose.y)
        mask = (radius >= .4) & (radius <= .65)
        unknown = np.zeros(len(x), dtype=bool)
        status = observed['terrain_map_status'].get(int(pose_stamps[i]))
        unknown_full = np.zeros(cells.shape,dtype=bool)
        if status and status.partial_output:
            for x0,y0,x1,y1 in np.asarray(status.unknown_bounds).reshape(-1,4):
                half = grid.info.resolution*.5
                unknown |= (x+half>=x0)&(x-half<=x1)&(y+half>=y0)&(y-half<=y1)
                ix0,ix1 = (math.floor((v-grid.info.origin.position.x)/grid.info.resolution) for v in (x0,x1))
                iy0,iy1 = (math.floor((v-grid.info.origin.position.y)/grid.info.resolution) for v in (y0,y1))
                if ix1<0 or iy1<0 or ix0>=grid.info.width or iy0>=grid.info.height: continue
                unknown_full[max(0,iy0):min(grid.info.height,iy1+1),
                             max(0,ix0):min(grid.info.width,ix1+1)] = True
        grid_rows.append({'stamp': stamp, 'consumer_usable':grid_usability[stamp], 'near_lethal': int(mask.sum()),
                          'expected_unknown_cells':int(unknown_full.sum()),
                          'unknown_cells_not_blocked':int((unknown_full&(cells!=100)).sum()),
                          'near_unknown_blocked':int((mask&unknown).sum()),
                          'near_lethal_outside_unknown':int((mask&~unknown).sum()),
                          'xy': np.column_stack([x[mask],y[mask]]).tolist()})
    summary = {'mode': args.mode, 'source_sha256': digest(args.source/'capture.sqlite3'),
               'window': [args.start, args.start+args.duration], 'frames': len(records),
               'contract': 'staged source replay; fine cloud pre-delivered 3x with identical identity/bytes; actual LOAM/local/ext/dynamic costmap; costmap service snapshot after same-frame consumer status; no static map/inflation/controller',
               'consumer_messages': len(consumers), 'grid_samples': len(grid_rows),
               'mask_unknown_ground':args.mask_unknown_ground,
               'consumer_usable_messages':sum(c.usable for c in consumers)}
    for topic in ('terrain_map', 'terrain_map_ext'):
        summary[topic] = {'valid_frames': sum(r[topic]['valid'] for r in records),
                          'ground_valid_frames':sum(r[topic]['ground_valid'] for r in records),
                          'partial_frames':sum(r[topic]['partial'] for r in records),
                          'reasons': dict(collections.Counter(r[topic]['reason'] for r in records))}
    usable_grids = [r for r in grid_rows if r['consumer_usable']]
    summary['usable_grid_samples'] = len(usable_grids)
    if usable_grids:
        summary['near_lethal_median'] = float(np.median([r['near_lethal'] for r in usable_grids]))
        summary['near_unknown_blocked_median'] = float(np.median([r['near_unknown_blocked'] for r in usable_grids]))
        summary['near_lethal_outside_unknown_median'] = float(np.median([r['near_lethal_outside_unknown'] for r in usable_grids]))
        summary['unblocked_unknown_cells'] = sum(r['unknown_cells_not_blocked'] for r in usable_grids)
    summary['effect_comparison_usable'] = all(summary[t]['ground_valid_frames'] == len(records)
                                                for t in ('terrain_map', 'terrain_map_ext')) and len(usable_grids)==len(records)
    summary['partial_costmap_observable'] = args.mask_unknown_ground and bool(usable_grids)
    consumer_rows = [{'stamp':ns(c.header.stamp),'consumed_at':ns(c.consumed_at),
                      'usable':c.usable,'reason':c.diagnostic,'accepted_points':c.accepted_points,
                      'rejected_points':c.rejected_points,'valid_until':ns(c.valid_until)} for c in consumers]
    for name, value in [('records.json',records), ('near_clouds.json',near_clouds), ('grids.json',grid_rows),
                        ('consumers.json',consumer_rows), ('summary.json',summary)]:
        (args.output/name).write_text(json.dumps(value, indent=2))
    print(json.dumps(summary), flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('action', choices=['capture', 'compare'])
    parser.add_argument('--bag', type=Path)
    parser.add_argument('--source', type=Path)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--duration', type=float, default=20.)
    parser.add_argument('--start', type=float, default=0.)
    parser.add_argument('--mode', choices=['legacy','strict','shadow','representative','spatial','temporal'], default='legacy')
    parser.add_argument('--mask-unknown-ground', action='store_true', help='experimental spatial unknown masks; partial output is not full-ground acceptance')
    parser.add_argument('--domain', type=int, default=221)
    parser.add_argument('--ray-origins', action='store_true', help='capture optional per-measurement ray diagnostics; never filters points')
    parser.add_argument('--save-input-every', type=int, default=0, help='save transformed input arrays every N comparison frames; 0 disables')
    args = parser.parse_args()
    if not 180 <= args.domain <= 232:
        parser.error('use an isolated Fast DDS domain between 180 and 232')
    if not math.isfinite(args.duration) or args.duration <= 0 or not math.isfinite(args.start) or args.start < 0:
        parser.error('invalid time window')
    if args.mask_unknown_ground and (args.action != 'compare' or args.mode not in ('representative','spatial','temporal')):
        parser.error('unknown masks require a filtered comparison')
    if args.save_input_every < 0:
        parser.error('save-input-every must be nonnegative')
    if args.output.exists():
        parser.error('output already exists; evidence must not be overwritten')
    if (args.action == 'capture' and args.bag is None) or (args.action == 'compare' and args.source is None):
        parser.error('capture requires --bag; compare requires --source')
    for p in Path('/proc').iterdir():
        if p.name.isdigit():
            try:
                if (p/'comm').read_text().strip() in ('pointlio_mappin','pointlio_mapping','terrainAnalysis','terrainAnalysisE','nav2_costmap_2d'):
                    parser.error('existing navigation experiment process; refusing concurrent run')
            except (OSError, PermissionError):
                pass
    args.output.mkdir(parents=True)
    os.environ.update(ROS_DOMAIN_ID=str(args.domain), ROS_LOCALHOST_ONLY='0', RMW_IMPLEMENTATION='rmw_fastrtps_cpp')
    for name in ('FASTRTPS_DEFAULT_PROFILES_FILE','FASTDDS_DEFAULT_PROFILES_FILE'):
        os.environ.pop(name, None)
    exp = Experiment(args)
    try:
        (capture if args.action == 'capture' else compare)(args, exp)
    except Exception as exc:
        (args.output/'failure.json').write_text(json.dumps({'error': str(exc)}, indent=2))
        raise
    finally:
        exp.close()


if __name__ == '__main__':
    main()
