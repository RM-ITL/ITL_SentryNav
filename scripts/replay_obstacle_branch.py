#!/usr/bin/env python3
"""Replay one immutable bag serially through two LIO baselines and a fine-cloud candidate."""
import argparse
import copy
import hashlib
import json
import os
import re
import signal
import sqlite3
import subprocess
import time
from collections import Counter
from pathlib import Path

import numpy as np
import yaml

ROOT = Path(__file__).resolve().parents[1]
VARIANTS = ('baseline', 'repeat', 'candidate')
LIDAR_TOPIC = '/sensor/mid360/lidar'
IMU_TOPIC = '/sensor/mid360/imu'


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('bag', type=Path)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--duration', type=float, default=20.0)
    parser.add_argument('--drain-s', type=float, default=0.0,
                        help='continue delivery after the target window so its final frame can acquire a right trajectory anchor')
    parser.add_argument('--domain', type=int, default=222)
    parser.add_argument('--save-fine', action='store_true')
    parser.add_argument('--imu-lead-ms', type=float, default=0.0,
                        help='controlled-delivery comparison: provide IMU through the scan end first')
    parser.add_argument('--omp-threads', type=int, default=0,
                        help='limit each Point-LIO child OpenMP runtime; 0 inherits the host default')
    parser.add_argument('--lockstep-lidar', action='store_true',
                        help='after IMU lead delivery, wait for each LIO_INPUT acknowledgement before continuing')
    parser.add_argument('--require-controlled-isolation', action='store_true',
                        help='also require exact primary pose/cloud equality in OMP1 lockstep mode')
    args = parser.parse_args()
    if (args.duration <= 0.0 or args.drain_s < 0.0 or args.imu_lead_ms < 0.0 or
            args.omp_threads < 0):
        parser.error('duration must be positive; drain, IMU lead, and OMP threads must be non-negative')
    if args.lockstep_lidar and args.imu_lead_ms <= 0.0:
        parser.error('--lockstep-lidar requires a positive --imu-lead-ms')
    if args.require_controlled_isolation and not (
            args.omp_threads == 1 and args.lockstep_lidar and args.imu_lead_ms > 0.0):
        parser.error('--require-controlled-isolation requires OMP1 lockstep with positive IMU lead')
    if not args.bag.is_dir() or not list(args.bag.glob('*.db3')):
        parser.error('bag must contain at least one db3 shard')
    if args.output.exists():
        parser.error('output directory already exists; refusing to overwrite evidence')

    os.environ['ROS_DOMAIN_ID'] = str(args.domain)
    os.environ['ROS_LOCALHOST_ONLY'] = '0'
    import rclpy
    from rclpy.serialization import deserialize_message
    from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
    from ament_index_python.packages import get_package_prefix
    from livox_ros_driver2.msg import CustomMsg
    from nav_msgs.msg import Odometry
    from rosgraph_msgs.msg import Clock
    from sensor_msgs.msg import Imu, PointCloud2
    from sentry_interfaces.msg import ObstacleCloudStatus

    args.output.mkdir(parents=True, exist_ok=True)
    if args.save_fine:
        (args.output / 'fine').mkdir(exist_ok=True)
    configs = ROOT / 'src/sentry_localization/config'
    params = yaml.safe_load((configs / 'point_lio_mid360.yaml').read_text())['/**']['ros__parameters']
    overlay = yaml.safe_load((configs / 'self_filter_chassis_520.yaml').read_text())['/**']['ros__parameters']
    params['preprocess'].update(overlay['preprocess'])
    params['common'].update(lid_topic='/branch_replay/lidar', imu_topic='/branch_replay/imu')
    params.update(use_sim_time=True)
    params.setdefault('debug', {})['trace_lio_input'] = True
    params['debug']['trace_lio_consumption'] = bool(args.lockstep_lidar)
    params['publish'].update(tf_send_en=False, path_en=False)
    params['pcd_save']['pcd_save_en'] = False

    rclpy.init()
    node = rclpy.create_node('obstacle_replay_probe')
    replay_qos = QoSProfile(
        history=HistoryPolicy.KEEP_LAST,
        depth=100,
        reliability=ReliabilityPolicy.BEST_EFFORT,
        durability=DurabilityPolicy.VOLATILE)
    lidar = node.create_publisher(CustomMsg, '/branch_replay/lidar', replay_qos)
    imu = node.create_publisher(Imu, '/branch_replay/imu', replay_qos)
    clock_pub = node.create_publisher(Clock, '/clock', 10)
    stamp_ns = lambda stamp: stamp.sec * 10**9 + stamp.nanosec

    clouds = {name: {} for name in VARIANTS}
    cloud_messages = {name: [] for name in VARIANTS}
    cloud_message_counts = Counter()
    pose_message_counts = Counter()
    duplicate_cloud_stamps = {name: [] for name in VARIANTS}
    duplicate_pose_stamps = {name: [] for name in VARIANTS}
    cloud_semantics = {name: {} for name in VARIANTS}
    cloud_padding = {name: {} for name in VARIANTS}
    cloud_offset_hashes = {name: {} for name in VARIANTS}
    poses = {name: {} for name in VARIANTS}
    statuses = Counter()
    status_records = []
    raw_frames = {}
    input_frame_sets = {name: set() for name in VARIANTS}
    published_source_frame_counts = Counter()
    seen_output_identities = set()
    duplicate_output_identities = []
    fine_messages = []
    fine_counts = []
    fine_target_counts = []
    fine_target_records = []
    fine_target_source_frames = set()
    multi_source_output_frames = []
    provenance_errors = []
    processes = []
    logs = []
    run_metrics = {}

    def fine_callback(message):
        # Keep the replay publisher lightweight.  Provenance validation and optional
        # compression are deliberately deferred until the candidate process stops;
        # doing Python set construction here can stall /clock delivery and create
        # artificial source-age failures in the process under test.
        fine_messages.append(message)

    def process_fine_messages():
        dtype_names = ['x', 'y', 'z', 'intensity', 'm_sec', 'm_nsec', 'frame_sec',
                       'frame_nsec', 'point_index', 'generation']
        dtype_formats = ['<f4'] * 4 + ['<i4', '<u4', '<i4', '<u4', '<u4', '<u4']
        for message in fine_messages:
            dtype = np.dtype({'names': dtype_names, 'formats': dtype_formats,
                              'offsets': list(range(0, 40, 4)),
                              'itemsize': message.point_step})
            points = np.frombuffer(message.data, dtype=dtype)
            ids = points['frame_sec'].astype(np.int64) * 10**9 + points['frame_nsec']
            times = points['m_sec'].astype(np.int64) * 10**9 + points['m_nsec']
            errors = 0
            for frame_ns in np.unique(ids):
                selected = ids == frame_ns
                indices = points['point_index'][selected]
                offsets = raw_frames.get(int(frame_ns))
                if offsets is None or np.any(indices >= len(offsets)):
                    errors += int(np.sum(selected))
                    continue
                errors += int(np.sum(times[selected] != frame_ns + offsets[indices]))
                errors += len(indices) - len(np.unique(indices))
            source_frames = {int(frame_ns) for frame_ns in np.unique(ids)}
            output_ns = stamp_ns(message.header.stamp)
            if len(source_frames) != 1:
                multi_source_output_frames.append({
                    'output_ns': output_ns,
                    'source_frame_ns': sorted(source_frames),
                })
            identities = {(int(frame_ns), int(index))
                          for frame_ns, index in zip(ids, points['point_index'])}
            repeated = identities & seen_output_identities
            if repeated:
                duplicate_output_identities.extend(sorted(repeated))
                errors += len(repeated)
            seen_output_identities.update(identities)
            published_source_frame_counts.update(source_frames)
            if errors:
                provenance_errors.append([output_ns, errors])
            fine_counts.append([output_ns, int(message.width)])
            target_source_frames = sorted(source_frames & input_frame_sets['candidate'])
            if target_source_frames:
                fine_target_counts.append([output_ns, int(message.width)])
                fine_target_source_frames.update(target_source_frames)
                fine_target_records.append({
                    'output_ns': output_ns,
                    'source_frame_ns': target_source_frames,
                    'width': int(message.width),
                })
            if args.save_fine:
                np.savez_compressed(
                    args.output / 'fine' / (str(output_ns) + '.npz'),
                    data=np.frombuffer(message.data, dtype=np.uint8),
                    point_step=message.point_step, width=message.width)

    def summarize_cloud(message):
        datatype_sizes = {1: 1, 2: 1, 3: 2, 4: 2, 5: 4, 6: 4, 7: 4, 8: 8}
        fields = [{
            'name': field.name,
            'offset': int(field.offset),
            'datatype': int(field.datatype),
            'count': int(field.count),
        } for field in message.fields]
        metadata = {
            'frame_id': message.header.frame_id,
            'height': int(message.height),
            'width': int(message.width),
            'fields': fields,
            'is_bigendian': bool(message.is_bigendian),
            'point_step': int(message.point_step),
            'row_step': int(message.row_step),
            'is_dense': bool(message.is_dense),
        }
        expected_size = metadata['height'] * metadata['row_step']
        data = np.frombuffer(message.data, dtype=np.uint8)
        if len(data) != expected_size:
            raise RuntimeError(
                f'cloud data size {len(data)} does not equal height*row_step {expected_size}')
        rows = data.reshape(metadata['height'], metadata['row_step'])
        if metadata['width']:
            points = np.vstack([
                row[:metadata['width'] * metadata['point_step']].reshape(
                    metadata['width'], metadata['point_step'])
                for row in rows
            ])
        else:
            points = np.empty((0, metadata['point_step']), dtype=np.uint8)

        declared = np.zeros(metadata['point_step'], dtype=bool)
        field_hashes = {}
        semantic = hashlib.sha256(
            json.dumps(metadata, sort_keys=True, separators=(',', ':')).encode())
        for field in fields:
            element_size = datatype_sizes.get(field['datatype'])
            if element_size is None or field['count'] <= 0:
                raise RuntimeError(f'unsupported PointField descriptor: {field}')
            end = field['offset'] + element_size * field['count']
            if field['offset'] < 0 or end > metadata['point_step']:
                raise RuntimeError(f'PointField exceeds point_step: {field}')
            declared[field['offset']:end] = True
            field_bytes = points[:, field['offset']:end].tobytes()
            field_hashes[field['name']] = hashlib.sha256(field_bytes).hexdigest()
            semantic.update(field_bytes)

        padding = hashlib.sha256(points[:, ~declared].tobytes())
        for row in rows:
            padding.update(row[metadata['width'] * metadata['point_step']:].tobytes())
        return {
            'metadata': metadata,
            'semantic_sha256': semantic.hexdigest(),
            'field_sha256': field_hashes,
            'padding_sha256': padding.hexdigest(),
            'offset_sha256': [
                hashlib.sha256(points[:, offset].tobytes()).hexdigest()
                for offset in range(metadata['point_step'])
            ],
        }

    def process_cloud_messages():
        for name, messages in cloud_messages.items():
            for message in messages:
                frame_ns = stamp_ns(message.header.stamp)
                summary = summarize_cloud(message)
                cloud_semantics[name][frame_ns] = {
                    'metadata': summary['metadata'],
                    'semantic_sha256': summary['semantic_sha256'],
                    'field_sha256': summary['field_sha256'],
                }
                cloud_padding[name][frame_ns] = summary['padding_sha256']
                cloud_offset_hashes[name][frame_ns] = summary['offset_sha256']

    def status_callback(message):
        statuses.update([message.diagnostic])
        status_records.append({
            'diagnostic': message.diagnostic,
            'healthy': bool(message.healthy),
            'complete': bool(message.complete),
            'header_ns': stamp_ns(message.header.stamp),
            'interval_start_ns': stamp_ns(message.interval_start),
            'interval_end_ns': stamp_ns(message.interval_end),
            'missing_trajectory_points': int(message.missing_trajectory_points),
            'pending_frames': int(message.pending_frames),
            'processing_ms': float(message.processing_ms),
        })

    for name in VARIANTS:
        def cloud_callback(message, key=name):
            frame_ns = stamp_ns(message.header.stamp)
            cloud_message_counts[key] += 1
            if frame_ns in clouds[key]:
                duplicate_cloud_stamps[key].append(frame_ns)
            clouds[key][frame_ns] = hashlib.sha256(bytes(message.data)).hexdigest()
            cloud_messages[key].append(message)

        def pose_callback(message, key=name):
            frame_ns = stamp_ns(message.header.stamp)
            pose_message_counts[key] += 1
            if frame_ns in poses[key]:
                duplicate_pose_stamps[key].append(frame_ns)
            p, q = message.pose.pose.position, message.pose.pose.orientation
            poses[key][frame_ns] = [p.x, p.y, p.z, q.x, q.y, q.z, q.w]

        node.create_subscription(PointCloud2, '/branch_replay/' + name + '/cloud_registered',
                                 cloud_callback, 100)
        node.create_subscription(Odometry, '/branch_replay/' + name + '/aft_mapped_to_init',
                                 pose_callback, 100)
    node.create_subscription(PointCloud2, '/branch_replay/candidate/cloud_registered_obstacles',
                             fine_callback, 50)
    node.create_subscription(ObstacleCloudStatus, '/branch_replay/candidate/obstacle_cloud_status',
                             status_callback, 100)

    def stop_process(process):
        if process is None:
            return
        if process.poll() is None:
            os.killpg(process.pid, signal.SIGINT)
        try:
            process.wait(timeout=5)
        except subprocess.TimeoutExpired:
            os.killpg(process.pid, signal.SIGKILL)
            process.wait(timeout=5)
        settle = time.monotonic() + 0.5
        while time.monotonic() < settle:
            rclpy.spin_once(node, timeout_sec=0.01)

    def replay_variant(name, binary):
        config = copy.deepcopy(params)
        config.setdefault('obstacle_cloud', {})['enabled'] = name == 'candidate'
        config_file = args.output / (name + '.yaml')
        config_file.write_text(yaml.safe_dump({'/**': {'ros__parameters': config}}))
        log_path = args.output / (name + '.log')
        log = open(log_path, 'w')
        logs.append(log)
        child_env = os.environ.copy()
        if args.omp_threads:
            # MP_PROC_NUM is fixed at compile time, but OMP_THREAD_LIMIT still
            # caps explicit num_threads clauses.  One worker removes OpenMP
            # reduction/scheduling variation for a causal branch-isolation run.
            child_env.update({
                'OMP_NUM_THREADS': str(args.omp_threads),
                'OMP_THREAD_LIMIT': str(args.omp_threads),
                'OMP_DYNAMIC': 'FALSE',
            })
        process = subprocess.Popen(
            [str(binary), '--ros-args', '-r', '__ns:=/branch_replay/' + name,
             '--params-file', str(config_file)], stdout=log, stderr=log,
            start_new_session=True, env=child_env)
        processes.append(process)

        deadline = time.monotonic() + 8
        while (lidar.get_subscription_count() < 1 or imu.get_subscription_count() < 1) and time.monotonic() < deadline:
            if process.poll() is not None:
                raise RuntimeError(name + ' Point-LIO startup failed; inspect its log')
            rclpy.spin_once(node, timeout_sec=0.02)
        if lidar.get_subscription_count() < 1 or imu.get_subscription_count() < 1:
            raise RuntimeError(name + ' DDS inputs were not discovered')
        # Graph discovery can report a matched endpoint before the underlying
        # writer/reader is ready for the first sample.  Let that handshake settle
        # before the first exact-once publish; otherwise a lockstep run can wait
        # forever on a sample that was dropped before the callback existed.
        settle_until = time.monotonic() + 0.5
        while time.monotonic() < settle_until:
            if process.poll() is not None:
                raise RuntimeError(name + ' Point-LIO exited during DDS settling')
            rclpy.spin_once(node, timeout_sec=0.01)
        pending_lidar = []
        counts = Counter()
        acknowledged_lidar = 0
        acknowledged_imu = 0
        live_trace_counts = Counter()
        trace_offset = 0
        trace_tail = b''
        trace_markers = {
            'imu_input': b'LIO_IMU_INPUT ',
            'lidar_input': b'LIO_INPUT ',
            'frame_done': b'LIO_FRAME_DONE ',
        }

        def refresh_live_traces():
            nonlocal trace_offset, trace_tail
            try:
                with log_path.open('rb') as trace_log:
                    trace_log.seek(trace_offset)
                    chunk = trace_log.read()
                    trace_offset = trace_log.tell()
            except FileNotFoundError:
                return
            if not chunk:
                return
            lines = (trace_tail + chunk).split(b'\n')
            trace_tail = lines.pop()
            for line in lines:
                for key, marker in trace_markers.items():
                    if marker in line:
                        live_trace_counts[key] += 1

        def wait_for_trace(key, expected):
            deadline = time.monotonic() + 5.0
            observed = 0
            while time.monotonic() < deadline:
                if process.poll() is not None:
                    raise RuntimeError(name + ' Point-LIO exited before lockstep acknowledgement')
                rclpy.spin_once(node, timeout_sec=0.005)
                refresh_live_traces()
                observed = live_trace_counts[key]
                if observed >= expected:
                    return
            raise RuntimeError(
                f'{name} lockstep timeout: expected {key} {expected}, observed {observed}')

        def publish_imu(message):
            nonlocal acknowledged_imu
            imu.publish(message)
            if args.lockstep_lidar:
                acknowledged_imu += 1
                # Point-LIO subscribes with SensorDataQoS (depth 5).  Keep the
                # unacknowledged burst below that reader depth so best-effort
                # delivery cannot silently discard part of an IMU batch.
                if acknowledged_imu % 4 == 0:
                    wait_for_trace('imu_input', acknowledged_imu)

        def publish_lidar(message):
            nonlocal acknowledged_lidar
            if args.lockstep_lidar:
                # Confirm the whole IMU batch before releasing its lidar.  A
                # per-IMU wait adds enough wall latency to expire the obstacle
                # branch's 0.2 s pending-frame budget and manufactures tails.
                wait_for_trace('imu_input', acknowledged_imu)
            lidar.publish(message)
            if not args.lockstep_lidar:
                return
            acknowledged_lidar += 1
            # LIO_INPUT acknowledges synchronizer consumption of this exact
            # lidar packet.  Do not wait for frame completion here: successor
            # IMU/lidar/clock samples must continue so the obstacle branch can
            # obtain a right-hand trajectory anchor.  Completion is checked
            # offline after shutdown.
            wait_for_trace('lidar_input', acknowledged_lidar)

        first_ns = None
        playback_start = time.monotonic()
        next_report = playback_start
        last_elapsed = 0.0
        for shard in sorted(args.bag.glob('*.db3')):
            database = sqlite3.connect('file:' + str(shard.resolve()) + '?mode=ro', uri=True)
            try:
                topics = {row[0]: row[1] for row in database.execute('select id,name from topics')
                          if row[1] in (LIDAR_TOPIC, IMU_TOPIC)}
                if len(topics) != 2:
                    raise RuntimeError('validated MID360 topics are missing from ' + str(shard))
                ids = ','.join(str(topic_id) for topic_id in topics)
                rows = database.execute(
                    'select timestamp,topic_id,data from messages where topic_id in (' + ids + ') order by timestamp')
                for timestamp, topic_id, data in rows:
                    if first_ns is None:
                        first_ns = timestamp
                        playback_start = time.monotonic()
                    elapsed = (timestamp - first_ns) / 1e9
                    last_elapsed = elapsed
                    if elapsed > args.duration + args.drain_s:
                        break
                    while time.monotonic() - playback_start < elapsed:
                        rclpy.spin_once(node, timeout_sec=0.002)
                    clock = Clock()
                    clock.clock.sec, clock.clock.nanosec = divmod(timestamp, 10**9)
                    clock_pub.publish(clock)
                    topic = topics[topic_id]
                    if topic == LIDAR_TOPIC:
                        message = deserialize_message(data, CustomMsg)
                        if elapsed <= args.duration:
                            input_frame_sets[name].add(int(message.timebase))
                        if name == 'candidate':
                            raw_frames[int(message.timebase)] = np.array(
                                [point.offset_time for point in message.points], dtype=np.int64)
                        if args.imu_lead_ms > 0:
                            end_ns = int(message.timebase) + max(
                                (point.offset_time for point in message.points), default=0)
                            pending_lidar.append((end_ns, message))
                        else:
                            publish_lidar(message)
                    else:
                        message = deserialize_message(data, Imu)
                        publish_imu(message)
                        while (pending_lidar and stamp_ns(message.header.stamp) >=
                               pending_lidar[0][0] + args.imu_lead_ms * 1e6):
                            ready_at = time.monotonic() + 0.02
                            while time.monotonic() < ready_at:
                                rclpy.spin_once(node, timeout_sec=0.002)
                            publish_lidar(pending_lidar.pop(0)[1])
                    counts[topic] += 1
                    rclpy.spin_once(node, timeout_sec=0)
                    if time.monotonic() > next_report:
                        print(json.dumps({'variant': name, 'seconds': round(elapsed, 1),
                                          'fine_frames': len(fine_messages),
                                          'lio_frames': len(clouds[name])}), flush=True)
                        next_report = time.monotonic() + 10
            finally:
                database.close()
            if first_ns is not None and last_elapsed > args.duration + args.drain_s:
                break

        if args.lockstep_lidar:
            wait_for_trace('imu_input', acknowledged_imu)
        delivery_wall_s = time.monotonic() - playback_start
        catchup_start = time.monotonic()
        deadline = catchup_start + max(1.0, args.drain_s + 1.0)
        while time.monotonic() < deadline:
            if process.poll() is not None:
                raise RuntimeError(name + ' Point-LIO exited during replay')
            rclpy.spin_once(node, timeout_sec=0.01)
        run_metrics[name] = {
            'input_messages': dict(counts),
            'delivery_wall_s': delivery_wall_s,
            'catchup_wall_s': time.monotonic() - catchup_start,
            'lockstep_lidar_acknowledgements': acknowledged_lidar,
            'lockstep_imu_acknowledgements': acknowledged_imu,
            'undelivered_pending_lidar': len(pending_lidar),
        }
        stop_process(process)
        log.flush()

    try:
        binary = Path(get_package_prefix('point_lio')) / 'lib/point_lio/pointlio_mapping'
        for variant in VARIANTS:
            replay_variant(variant, binary)
        process_fine_messages()
        process_cloud_messages()

        input_sets_exact = (input_frame_sets['baseline'] == input_frame_sets['repeat'] ==
                            input_frame_sets['candidate'])
        common = sorted(set(poses['baseline']) & set(poses['repeat']) & set(poses['candidate']))
        variation, changed = [], []
        for stamp in common:
            baseline = np.array(poses['baseline'][stamp])
            variation.append(float(np.max(np.abs(baseline - poses['repeat'][stamp]))))
            changed.append(float(np.max(np.abs(baseline - poses['candidate'][stamp]))))

        terminal_records = {}
        for record in status_records:
            frame_ns = record['interval_start_ns']
            if frame_ns > 0 and record['diagnostic'] != 'output_stale':
                # The last non-stale status for a source frame is its terminal
                # outcome.  Periodic output_stale records refer to the previous
                # output watermark and must not overwrite that outcome.
                terminal_records[frame_ns] = record
        frame_outcomes = {
            frame_ns: record['diagnostic']
            for frame_ns, record in terminal_records.items()
        }
        target_frames = sorted(input_frame_sets['candidate'])
        target_frame_set = set(target_frames)
        published_frame_set = set(published_source_frame_counts)
        target_published = sorted(target_frame_set & published_frame_set)
        first_published_ns = target_published[0] if target_published else None
        startup_frames = [frame for frame in target_frames
                          if first_published_ns is None or frame < first_published_ns]
        stable_frames = [frame for frame in target_frames
                         if first_published_ns is not None and frame >= first_published_ns]
        missing_target = sorted(target_frame_set - published_frame_set)
        missing_stable = sorted(set(stable_frames) - published_frame_set)

        def outcome_counts(frames):
            return dict(Counter(frame_outcomes.get(frame, 'no_terminal_status') for frame in frames))

        def status_entries(frames):
            entries = []
            for frame in frames:
                record = terminal_records.get(frame)
                if record is None:
                    entries.append({
                        'source_frame_ns': frame,
                        'diagnostic': 'no_terminal_status',
                    })
                else:
                    entries.append({
                        'source_frame_ns': frame,
                        'diagnostic': record['diagnostic'],
                        'healthy': record['healthy'],
                        'complete': record['complete'],
                        'missing_trajectory_points': record['missing_trajectory_points'],
                        'interval_end_ns': record['interval_end_ns'],
                        'processing_ms': record['processing_ms'],
                    })
            return entries

        target_statuses = status_entries(target_frames)
        stable_statuses = status_entries(stable_frames)
        target_status_counts = dict(Counter(
            entry['diagnostic'] for entry in target_statuses))
        stable_status_counts = dict(Counter(
            entry['diagnostic'] for entry in stable_statuses))
        guard_status_counts = dict(Counter(
            diagnostic for frame, diagnostic in frame_outcomes.items()
            if frame not in target_frame_set))
        guard_tail_frame_ns = sorted(
            frame for frame, diagnostic in frame_outcomes.items()
            if frame not in target_frame_set and diagnostic == 'trajectory_uncovered_tail')
        target_fine_source_frames = sorted(fine_target_source_frames & target_frame_set)
        target_fine_source_frame_set = set(target_fine_source_frames)
        startup_frame_set = set(startup_frames)
        stable_frame_set = set(stable_frames)
        allowed_startup = {'trajectory_not_initialized', 'trajectory_uncovered_start'}
        target_status_contract = (
            bool(target_frames) and first_published_ns is not None and bool(stable_frames) and
            target_status_counts.get('no_terminal_status', 0) == 0 and
            all(
                entry['diagnostic'] in allowed_startup and
                not entry.get('healthy', True) and not entry.get('complete', True) and
                entry.get('missing_trajectory_points', 0) > 0
                for entry in target_statuses
                if entry['source_frame_ns'] in startup_frame_set) and
            all(
                entry['diagnostic'] == 'ok' and entry.get('healthy', False) and
                entry.get('complete', False) and
                entry.get('missing_trajectory_points', 1) == 0
                for entry in stable_statuses))
        fine_target_coverage_complete = (
            bool(stable_frames) and target_fine_source_frame_set == stable_frame_set and
            not missing_stable)

        healthy_processing_by_frame = {}
        for record in status_records:
            if record['diagnostic'] == 'ok' and record['complete']:
                healthy_processing_by_frame[record['interval_start_ns']] = record['processing_ms']
        pose_stamp_sets_exact = (
            set(poses['baseline']) == set(poses['repeat']) == set(poses['candidate']))
        primary_cloud_stamp_sets_exact = (
            set(clouds['baseline']) == set(clouds['repeat']) == set(clouds['candidate']))
        primary_cloud_pose_stamp_sets_exact = all(
            set(clouds[name]) == set(poses[name]) for name in VARIANTS)
        baseline_repeat_pose_exact = poses['baseline'] == poses['repeat']
        branch_pose_exact = poses['baseline'] == poses['candidate']
        repeat_pose_variation = max(variation, default=None)
        branch_pose_difference = max(changed, default=None)
        repeat_envelope_limit = max(1e-8, (repeat_pose_variation or 0.0) * 2)
        if not common:
            pose_comparison_conclusion = 'no_common_pose_frames'
        elif repeat_pose_variation > 1e-8:
            pose_comparison_conclusion = 'inconclusive_repeat_nondeterminism'
        elif branch_pose_difference <= 1e-8:
            pose_comparison_conclusion = 'identical_within_1e-8_at_compared_stamps'
        else:
            pose_comparison_conclusion = 'candidate_differs_from_repeatable_baseline'
        startup_span_s = (
            (first_published_ns - target_frames[0]) / 1e9
            if first_published_ns is not None and target_frames else None)
        processing_samples = list(healthy_processing_by_frame.values())
        stable_processing_samples = [
            terminal_records[frame]['processing_ms'] for frame in stable_frames
            if frame in terminal_records and terminal_records[frame]['diagnostic'] == 'ok' and
            terminal_records[frame]['complete']]
        processing_p99_ms = (float(np.percentile(processing_samples, 99))
                             if processing_samples else None)
        stable_processing_p99_ms = (float(np.percentile(stable_processing_samples, 99))
                                    if stable_processing_samples else None)
        result = dict(
            duration_s=args.duration,
            drain_s=args.drain_s,
            imu_lead_ms=args.imu_lead_ms,
            omp_threads=args.omp_threads,
            lockstep_lidar=args.lockstep_lidar,
            require_controlled_isolation=args.require_controlled_isolation,
            serial_execution=True,
            run_metrics=run_metrics,
            input_frame_sets_exact=input_sets_exact,
            target_lidar_frames=len(target_frames),
            target_lidar_frame_ns=target_frames,
            target_published_frames=len(target_published),
            target_published_frame_ns=target_published,
            target_startup_frames=len(startup_frames),
            target_startup_span_s=startup_span_s,
            stable_target_frames=len(stable_frames),
            stable_published_frames=len(stable_frames) - len(missing_stable),
            first_published_source_ns=first_published_ns,
            target_missing_frame_ns=missing_target,
            stable_missing_frame_ns=missing_stable,
            startup_outcome_counts=outcome_counts(startup_frames),
            target_status_counts=target_status_counts,
            stable_status_counts=stable_status_counts,
            target_statuses=target_statuses,
            target_status_contract=target_status_contract,
            target_missing_outcome_counts=outcome_counts(missing_target),
            stable_missing_outcome_counts=outcome_counts(missing_stable),
            guard_status_counts=guard_status_counts,
            guard_tail_frame_ns=guard_tail_frame_ns,
            fine_target_source_frame_ns=target_fine_source_frames,
            fine_target_source_frame_count=len(target_fine_source_frames),
            fine_target_coverage_complete=fine_target_coverage_complete,
            duplicate_source_frame_publications={
                str(frame): count for frame, count in published_source_frame_counts.items()
                if count != 1},
            duplicate_output_identities=len(duplicate_output_identities),
            multi_source_output_frames=multi_source_output_frames,
            lio_frame_counts={name: len(values) for name, values in clouds.items()},
            primary_cloud_message_counts={name: cloud_message_counts[name] for name in VARIANTS},
            primary_pose_message_counts={name: pose_message_counts[name] for name in VARIANTS},
            duplicate_primary_cloud_stamps={
                name: values for name, values in duplicate_cloud_stamps.items() if values},
            duplicate_primary_pose_stamps={
                name: values for name, values in duplicate_pose_stamps.items() if values},
            primary_cloud_stamp_sets_exact=primary_cloud_stamp_sets_exact,
            primary_cloud_pose_stamp_sets_exact=primary_cloud_pose_stamp_sets_exact,
            baseline_repeat_identical=clouds['baseline'] == clouds['repeat'],
            branch_lio_identical=clouds['baseline'] == clouds['candidate'],
            cloud_semantic_stamp_sets_exact=(
                set(cloud_semantics['baseline']) == set(cloud_semantics['repeat']) ==
                set(cloud_semantics['candidate'])),
            baseline_repeat_cloud_semantic_exact=(
                cloud_semantics['baseline'] == cloud_semantics['repeat']),
            branch_cloud_semantic_exact=(
                cloud_semantics['baseline'] == cloud_semantics['candidate']),
            baseline_repeat_cloud_padding_exact=(
                cloud_padding['baseline'] == cloud_padding['repeat']),
            branch_cloud_padding_exact=(
                cloud_padding['baseline'] == cloud_padding['candidate']),
            compared_pose_frames=len(common),
            pose_stamp_sets_exact=pose_stamp_sets_exact,
            baseline_repeat_pose_exact=baseline_repeat_pose_exact,
            branch_pose_exact=branch_pose_exact,
            max_baseline_pose_variation=repeat_pose_variation,
            max_branch_pose_difference=branch_pose_difference,
            branch_difference_below_twice_repeat_variation=(
                bool(variation) and branch_pose_difference <= repeat_envelope_limit),
            pose_comparison_conclusion=pose_comparison_conclusion,
            fine_frames=fine_counts,
            fine_target_frames=fine_target_counts,
            fine_target_records=fine_target_records,
            fine_status_counts=dict(statuses),
            fine_processing_sample_frames=len(processing_samples),
            fine_processing_p99_ms=processing_p99_ms,
            fine_processing_max_ms=max(processing_samples, default=None),
            stable_processing_sample_frames=len(stable_processing_samples),
            stable_processing_p99_ms=stable_processing_p99_ms,
            stable_processing_max_ms=max(stable_processing_samples, default=None),
            provenance_errors=provenance_errors)

        input_traces = {}
        for name in VARIANTS:
            log_text = (args.output / (name + '.log')).read_text(errors='replace')
            input_traces[name] = {
                'lidar_batches': re.findall(r'LIO_INPUT ([^\n]+)', log_text),
                'imu_inputs': re.findall(r'LIO_IMU_INPUT ([^\n]+)', log_text),
                'frame_done': re.findall(r'LIO_FRAME_DONE ([^\n]+)', log_text),
            }
        result['lio_input_frame_counts'] = {
            name: len(trace['lidar_batches']) for name, trace in input_traces.items()}
        result['imu_input_counts'] = {
            name: len(trace['imu_inputs']) for name, trace in input_traces.items()}
        result['completed_lio_frame_counts'] = {
            name: len(trace['frame_done']) for name, trace in input_traces.items()}
        result['lio_input_and_fifo_exact'] = (
            input_traces['baseline']['lidar_batches'] ==
            input_traces['repeat']['lidar_batches'] ==
            input_traces['candidate']['lidar_batches'])
        result['full_consumption_trace_exact'] = (
            input_traces['baseline'] == input_traces['repeat'] == input_traces['candidate'])
        result['lio_trace_counts_match_delivered_lidar'] = all(
            len(input_traces[name]['lidar_batches']) ==
            run_metrics[name]['input_messages'].get(LIDAR_TOPIC, 0)
            for name in VARIANTS)
        result['frame_done_counts_match_delivered_lidar'] = all(
            len(input_traces[name]['frame_done']) ==
            run_metrics[name]['input_messages'].get(LIDAR_TOPIC, 0)
            for name in VARIANTS)
        result['imu_trace_counts_match_delivered_imu'] = all(
            len(input_traces[name]['imu_inputs']) ==
            run_metrics[name]['input_messages'].get(IMU_TOPIC, 0)
            for name in VARIANTS)
        target_acceptance_pass = (
            target_status_contract and
            fine_target_coverage_complete and
            not duplicate_output_identities and
            not multi_source_output_frames and
            not result['duplicate_source_frame_publications'] and
            not provenance_errors)
        result['target_acceptance_pass'] = target_acceptance_pass
        result['input_isolation_pass'] = (
            input_sets_exact and bool(target_frames) and
            result['lio_input_and_fifo_exact'] and
            result['lio_trace_counts_match_delivered_lidar'])
        result['controlled_input_isolation_pass'] = (
            args.lockstep_lidar and result['input_isolation_pass'] and
            result['full_consumption_trace_exact'] and
            result['frame_done_counts_match_delivered_lidar'] and
            result['imu_trace_counts_match_delivered_imu'])
        result['trajectory_source_replay_pass'] = (
            target_acceptance_pass and result['input_isolation_pass'] and bool(common))
        result['controlled_numerical_isolation_pass'] = (
            args.omp_threads == 1 and args.lockstep_lidar and args.imu_lead_ms > 0.0 and
            all(
                metrics['undelivered_pending_lidar'] == 0 and
                metrics['lockstep_lidar_acknowledgements'] ==
                metrics['input_messages'].get(LIDAR_TOPIC, 0) and
                metrics['lockstep_imu_acknowledgements'] ==
                metrics['input_messages'].get(IMU_TOPIC, 0)
                for metrics in run_metrics.values()) and
            result['controlled_input_isolation_pass'] and
            result['trajectory_source_replay_pass'] and
            pose_stamp_sets_exact and baseline_repeat_pose_exact and branch_pose_exact and
            bool(clouds['baseline']) and primary_cloud_stamp_sets_exact and
            primary_cloud_pose_stamp_sets_exact and
            not result['duplicate_primary_cloud_stamps'] and
            not result['duplicate_primary_pose_stamps'] and
            all(
                result['primary_cloud_message_counts'][name] == len(clouds[name]) and
                result['primary_pose_message_counts'][name] == len(poses[name])
                for name in VARIANTS) and
            result['cloud_semantic_stamp_sets_exact'] and
            set(clouds['baseline']) == set(clouds['repeat']) == set(clouds['candidate']) and
            result['baseline_repeat_cloud_semantic_exact'] and
            result['branch_cloud_semantic_exact'] and
            result['baseline_repeat_cloud_padding_exact'] and
            result['branch_cloud_padding_exact'] and
            result['baseline_repeat_identical'] and result['branch_lio_identical'])
        if (result['baseline_repeat_identical'] and result['branch_lio_identical']):
            result['cloud_byte_comparison_conclusion'] = 'raw_bytes_exact'
        elif (result['baseline_repeat_cloud_semantic_exact'] and
              result['branch_cloud_semantic_exact']):
            result['cloud_byte_comparison_conclusion'] = 'declared_fields_exact_padding_differs'
        else:
            result['cloud_byte_comparison_conclusion'] = 'declared_fields_differ'
        result['requested_acceptance_pass'] = (
            result['trajectory_source_replay_pass'] and
            (not args.require_controlled_isolation or
             result['controlled_numerical_isolation_pass']))
        pose_records = {
            name: {str(stamp): value for stamp, value in sorted(records.items())}
            for name, records in poses.items()}
        cloud_records = {
            name: {str(stamp): value for stamp, value in sorted(records.items())}
            for name, records in clouds.items()}
        (args.output / 'pose_records.json').write_text(json.dumps(pose_records, indent=2) + '\n')
        (args.output / 'cloud_records.json').write_text(json.dumps(cloud_records, indent=2) + '\n')
        semantic_records = {
            name: {str(stamp): value for stamp, value in sorted(records.items())}
            for name, records in cloud_semantics.items()
        }
        padding_records = {
            name: {str(stamp): value for stamp, value in sorted(records.items())}
            for name, records in cloud_padding.items()
        }
        offset_records = {
            name: {str(stamp): value for stamp, value in sorted(records.items())}
            for name, records in cloud_offset_hashes.items()
        }
        (args.output / 'cloud_semantic_records.json').write_text(
            json.dumps(semantic_records, indent=2) + '\n')
        (args.output / 'cloud_padding_records.json').write_text(
            json.dumps(padding_records, indent=2) + '\n')
        (args.output / 'cloud_offset_records.json').write_text(
            json.dumps(offset_records, indent=2) + '\n')
        (args.output / 'input_traces.json').write_text(json.dumps(input_traces, indent=2) + '\n')
        (args.output / 'status_records.json').write_text(json.dumps(status_records, indent=2) + '\n')
        (args.output / 'result.json').write_text(json.dumps(result, ensure_ascii=False, indent=2) + '\n')
        summary = {key: value for key, value in result.items()
                   if key not in ('fine_frames', 'fine_target_frames', 'fine_target_records',
                                  'target_lidar_frame_ns', 'target_published_frame_ns',
                                  'target_statuses', 'target_missing_frame_ns',
                                  'fine_target_source_frame_ns')}
        print(json.dumps(summary, ensure_ascii=False), flush=True)

        return int(not result['requested_acceptance_pass'])
    finally:
        for process in processes:
            stop_process(process)
        for log in logs:
            log.close()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    raise SystemExit(main())
