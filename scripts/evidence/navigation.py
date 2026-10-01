"""Read-only navigation evidence analysis; observations do not identify physical obstacles."""

from collections import Counter, defaultdict
from contextlib import closing
from datetime import datetime, timezone
import math
from pathlib import Path
import sqlite3

import numpy as np

from check_bag_contents import TOPIC_TYPES, check_topics, inspect
from .inventory import file_digest
from .navigation_math import Grid, PoseSeries, Transform, TransformSeries, command_statistics, match_grid, yaw_from_quaternion

COMMANDS = ('/cmd_vel_nav2_result', '/cmd_vel_gated', '/cmd_vel', '/chassis/state')
GRID_TOPICS = ('/map', '/local_costmap/costmap_raw', '/global_costmap/costmap_raw')
STATE_TOPICS = ('/sensor/mid360/health/state', '/localization/status/state',
                '/sentry_frame_adapter/status/state', '/safety_gate/status/state', '/sentry_bridge/status/state')
EXPECTED_TYPES = {topic: TOPIC_TYPES[topic] for topic in ('/odom', *COMMANDS, *GRID_TOPICS, '/safety_gate/status')}
EXPECTED_TYPES.update({'/plan': 'nav_msgs/msg/Path', '/rosout': 'rcl_interfaces/msg/Log',
                       '/tf': 'tf2_msgs/msg/TFMessage', '/tf_static': 'tf2_msgs/msg/TFMessage',
                       '/navigate_to_pose/_action/status': 'action_msgs/msg/GoalStatusArray'})
EXPECTED_TYPES.update(dict.fromkeys(STATE_TOPICS, 'sentry_interfaces/msg/HealthState'))
# Stable origin reproduces the earlier 09-28 analysis, independent of newly recorded companion topics.
ORIGIN_TOPICS = ('/odom', '/aft_mapped_to_init', *COMMANDS, '/plan', *GRID_TOPICS,
                 '/rosout', '/safety_gate/status', '/tf_static', '/terrain_map')


def measurement_stamp(message):
    stamp = message.header.stamp
    if stamp.sec < 0 or not 0 <= stamp.nanosec < 1_000_000_000:
        raise ValueError('Invalid measurement timestamp')
    return stamp.sec + stamp.nanosec * 1e-9


def grid_message(message, bag_stamp, static):
    info = message.info if static else message.metadata
    width, height = (info.width, info.height) if static else (info.size_x, info.size_y)
    q = info.origin.orientation
    origin = Transform(info.origin.position.x, info.origin.position.y, yaw_from_quaternion(q.x, q.y, q.z, q.w))
    if len(message.data) != width * height:
        raise ValueError('Grid payload length does not match dimensions')
    stamp = measurement_stamp(message)
    return Grid(stamp or bag_stamp, bag_stamp, message.header.frame_id,
                info.resolution, origin, np.asarray(message.data, dtype=np.int16).reshape(height, width), static)


def read_run(run):
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message

    run = Path(run)
    if run.is_symlink() or not run.is_dir():
        raise ValueError('Experiment must be a regular directory')
    bag = run / 'bag'
    validation = inspect(bag, 'raw')
    if not validation['结构通过']:
        raise ValueError('Bag structure is invalid: ' + '; '.join(validation['结构错误']))
    paths = [bag / 'metadata.yaml', *[bag / name for name in validation['声明分片']]]
    before = {path.name: file_digest(path) for path in paths}
    data = {'run': str(run.resolve()), 'validation': validation, 'poses': [], 'plans': [], 'logs': [],
            'gate': [], 'transforms': [], 'actions': [], 'states': [], 'decode_errors': [],
            'commands': {topic: [] for topic in COMMANDS}, 'grids': {topic: [] for topic in GRID_TOPICS},
            'source_files': before, 'nonplanar_tf_records': 0}
    origin = None
    classes = {}
    selected = tuple(EXPECTED_TYPES)
    for name in validation['声明分片']:
        path = bag / name
        with closing(sqlite3.connect(path.resolve().as_uri() + '?mode=ro&immutable=1', uri=True)) as db:
            first = db.execute('SELECT MIN(m.timestamp) FROM messages m JOIN topics t ON m.topic_id=t.id '
                               'WHERE t.name IN (' + ','.join('?' * len(ORIGIN_TOPICS)) + ')', ORIGIN_TOPICS).fetchone()[0]
            if first is not None:
                origin = min(origin, first) if origin is not None else first
            query = ('SELECT m.timestamp,t.name,t.type,m.data FROM messages m JOIN topics t ON m.topic_id=t.id '
                     'WHERE t.name IN (' + ','.join('?' * len(selected)) + ') ORDER BY m.timestamp')
            for timestamp, topic, kind, payload in db.execute(query, selected):
                bag_stamp = timestamp * 1e-9
                try:
                    if kind != EXPECTED_TYPES[topic]:
                        raise ValueError('Unexpected topic type: ' + kind)
                    if kind not in classes:
                        classes[kind] = get_message(kind)
                    message = deserialize_message(payload, classes[kind])
                    if topic in COMMANDS:
                        data['commands'][topic].append(dict(bag_stamp=bag_stamp, vx=message.linear.x,
                                                            vy=message.linear.y, wz=message.angular.z))
                    elif topic == '/odom':
                        pose = message.pose.pose.position
                        if not np.isfinite([pose.x, pose.y]).all() or measurement_stamp(message) <= 0:
                            raise ValueError('Invalid odometry position/stamp')
                        data['poses'].append(dict(bag_stamp=bag_stamp, stamp=measurement_stamp(message),
                            frame=message.header.frame_id, x=pose.x, y=pose.y,
                            twist=[message.twist.twist.linear.x, message.twist.twist.linear.y, message.twist.twist.angular.z]))
                    elif topic in GRID_TOPICS:
                        data['grids'][topic].append(grid_message(message, bag_stamp, topic == '/map'))
                    elif topic == '/plan':
                        points = [[pose.pose.position.x, pose.pose.position.y] for pose in message.poses]
                        if points and not np.isfinite(points).all():
                            raise ValueError('Nonfinite path')
                        data['plans'].append(dict(bag_stamp=bag_stamp, stamp=measurement_stamp(message) or bag_stamp,
                                                 frame=message.header.frame_id, points=points))
                    elif topic == '/rosout':
                        data['logs'].append(dict(bag_stamp=bag_stamp, node=message.name, level=message.level, text=message.msg))
                    elif topic == '/safety_gate/status':
                        data['gate'].append(dict(bag_stamp=bag_stamp, healthy=message.healthy,
                                                 degraded=message.degraded, diagnostic=message.diagnostic))
                    elif topic in STATE_TOPICS:
                        data['states'].append(dict(bag_stamp=bag_stamp, topic=topic, schema_version=message.schema_version,
                            component=message.component, flags=message.flags, healthy=message.healthy,
                            required_sources=message.required_sources, missing_sources=message.missing_sources,
                            stale_sources=message.stale_sources, unhealthy_sources=message.unhealthy_sources))
                    elif topic == '/navigate_to_pose/_action/status':
                        for status in message.status_list:
                            data['actions'].append(dict(bag_stamp=bag_stamp,
                                uuid=bytes(status.goal_info.goal_id.uuid).hex(), status=int(status.status)))
                    elif topic in ('/tf', '/tf_static'):
                        for transform in message.transforms:
                            q, position = transform.transform.rotation, transform.transform.translation
                            try:
                                yaw = yaw_from_quaternion(q.x, q.y, q.z, q.w)
                            except ValueError:
                                data['nonplanar_tf_records'] += 1
                                continue
                            if not np.isfinite([position.x, position.y]).all():
                                raise ValueError('Nonfinite TF translation')
                            data['transforms'].append(dict(bag_stamp=bag_stamp, parent=transform.header.frame_id,
                                child=transform.child_frame_id, stamp=measurement_stamp(transform),
                                static=topic == '/tf_static', xy_yaw=[position.x, position.y, yaw]))
                except (ValueError, TypeError, RuntimeError, ImportError, AttributeError) as error:
                    data['decode_errors'].append({'shard': name, 'topic': topic, 'bag_stamp': bag_stamp, 'error': str(error)})
    if origin is None:
        raise ValueError('No navigation analysis topics in recording')
    data['t0'] = origin * 1e-9
    for key in ('poses', 'plans', 'logs', 'gate', 'actions', 'states'):
        data[key].sort(key=lambda row: row.get('bag_stamp', row.get('stamp', 0)))
        for row in data[key]:
            row['t'] = (row['stamp'] if key == 'poses' else row['bag_stamp']) - data['t0']
    for rows in data['commands'].values():
        rows.sort(key=lambda row: row['bag_stamp'])
        for row in rows:
            row['t'] = row['bag_stamp'] - data['t0']
    for grids in data['grids'].values():
        grids.sort(key=lambda grid: grid.stamp)
    after = {path.name: file_digest(path) for path in paths}
    if before != after:
        raise ValueError('Source changed during analysis; results are not a frozen recording')
    data['source_hashes_unchanged'] = True
    return data


def controller_intervals(logs, end_time):
    intervals, unmatched, active = [], [], None
    for log in logs:
        if log['node'].split('/')[-1] != 'controller_server':
            continue
        text = log['text']
        if text == 'Received a goal, begin computing control effort.':
            if active is not None:
                intervals.append(dict(start=active, end=log['t'], outcome='superseded_log_interval', evidence='controller_log'))
            active = log['t']
        elif 'Reached the goal!' in text or 'Goal was canceled. Stopping' in text:
            if active is None:
                unmatched.append(log)
            else:
                intervals.append(dict(start=active, end=log['t'],
                    outcome='succeeded_log' if 'Reached the goal!' in text else 'canceled_log', evidence='controller_log'))
                active = None
    if active is not None:
        intervals.append(dict(start=active, end=end_time, outcome='open_at_record_end', evidence='controller_log'))
    return intervals, unmatched


def action_transitions(rows):
    goals = {}
    for row in rows:
        transitions = goals.setdefault(row['uuid'], [])
        if not transitions or transitions[-1]['status'] != row['status']:
            transitions.append({'t': row['t'], 'status': row['status']})
    return [{'uuid': uuid, 'transitions': transitions} for uuid, transitions in goals.items()]


def range_or_none(values):
    valid = [value for value in values if value is not None]
    return [min(valid), max(valid)] if valid else None


def summarize(data, windows=None, *, max_pose_gap=.3, max_map_age=3., causal_maps=False, max_tf_age=.5):
    t0 = data['t0']
    poses = PoseSeries(data['poses'], max_pose_gap)
    transforms = TransformSeries(data['transforms'], max_tf_age)
    warnings = []
    for topic in ('/odom', '/plan', '/safety_gate/status', '/cmd_vel_nav2_result', '/local_costmap/costmap_raw'):
        if data['validation']['消息数'].get(topic, 0) == 0:
            warnings.append('Missing ' + topic + '; related metrics are unavailable.')
    if poses.regressions:
        warnings.append('Odometry measurement stamps are not strictly increasing; interpolation is disabled.')
    if transforms.ambiguous:
        warnings.append('Conflicting static/dynamic TF edges are excluded from spatial alignment.')
    if not data['validation']['消息数'].get('/navigate_to_pose/_action/status', 0):
        warnings.append('Action status is absent; controller log intervals have no recovered action UUID.')
    elif not data['actions']:
        warnings.append('Action status messages have no decoded goal entries; no action UUID is available.')
    if data['decode_errors']:
        warnings.append('Some selected messages could not be decoded; consult decode_errors before using metrics.')

    def pose_in(stamp, frame):
        sample = poses.at(stamp)
        if sample is None:
            return None
        xy, source, age = sample
        transform = transforms.lookup(source, frame, stamp)
        return None if transform is None else (transform.apply(xy), age)

    costmaps = []
    for grid in data['grids']['/local_costmap/costmap_raw']:
        sample = pose_in(grid.stamp, grid.frame)
        row = {'t': grid.stamp-t0, 'bag_t': grid.bag_stamp-t0, 'frame': grid.frame,
               'center_cost': None, 'nearest_lethal_m': None, 'pose_match_age_s': None, 'inside_grid': False}
        if sample:
            xy, age = sample
            values, valid = grid.cells([xy])
            row.update(x=float(xy[0]), y=float(xy[1]), pose_match_age_s=age, inside_grid=bool(valid[0]))
            if valid[0]:
                row['center_cost'] = int(values[0])
            if len(grid.obstacle_centres):
                row['nearest_lethal_m'] = float(np.linalg.norm(grid.obstacle_centres-xy, axis=1).min())
        costmaps.append(row)

    routes = []
    for plan in data['plans']:
        if not plan['points']:
            continue
        row = {'t': plan['t'], 'frame': plan['frame'], 'endpoint': plan['points'][-1],
               'path_max_cost': None, 'path_soft_fraction': None, 'path_collision_cells': None,
               'path_unknown_cells': None, 'map_dt_s': None, 'points_inside_grid': 0, 'points_total': len(plan['points']),
               'endpoint_global_cost': None, 'endpoint_static_value': None}
        grid = match_grid(data['grids']['/local_costmap/costmap_raw'], plan['stamp'], max_map_age, causal_maps)
        transform = transforms.lookup(plan['frame'], grid.frame, plan['stamp']) if grid else None
        if grid and transform:
            costs, valid = grid.cells(transform.apply(plan['points']))
            costs = costs[valid]
            row.update(map_dt_s=grid.stamp-plan['stamp'], points_inside_grid=int(valid.sum()))
            if len(costs):
                row.update(path_max_cost=int(costs.max()), path_soft_fraction=float(np.mean((costs > 0) & (costs < 253))),
                           path_collision_cells=int(np.sum((costs == 253) | (costs == 254))),
                           path_unknown_cells=int(np.sum(costs == 255)))
        for topic, key in (('/global_costmap/costmap_raw', 'endpoint_global_cost'), ('/map', 'endpoint_static_value')):
            candidates = data['grids'][topic]
            if topic == '/map':
                eligible = [candidate for candidate in candidates if candidate.bag_stamp <= plan['bag_stamp']]
                grid = max(eligible, key=lambda candidate: candidate.bag_stamp) if eligible else None
            else:
                grid = match_grid(candidates, plan['stamp'], max_map_age, causal_maps)
            transform = transforms.lookup(plan['frame'], grid.frame, plan['stamp']) if grid else None
            if grid and transform:
                value, valid = grid.cells(transform.apply([plan['points'][-1]]))
                if valid[0]:
                    row[key] = int(value[0])
        routes.append(row)
    if costmaps and not any(row['pose_match_age_s'] is not None for row in costmaps):
        warnings.append('No costmap has a valid pose/time/frame match; centre costs are unavailable.')
    if routes and not any(row['path_max_cost'] is not None for row in routes):
        warnings.append('No path has a valid local-grid match; collision counts are unavailable, not zero.')

    observed_times = [row['t'] for group in ('logs', 'plans', 'gate', 'actions') for row in data[group]]
    observed_times += [row['t'] for rows in data['commands'].values() for row in rows]
    observed_times += [row['t'] for row in data['poses']]
    end_time = max(observed_times, default=0.)
    intervals, unmatched = controller_intervals(data['logs'], end_time)
    for interval in intervals:
        command = command_statistics(data['commands']['/cmd_vel_nav2_result'], interval['start'], interval['end'])
        cells = [row for row in costmaps if interval['start'] <= row['t'] <= interval['end']]
        plans = [row for row in data['plans'] if interval['start']-.5 <= row['t'] <= interval['end'] and row['points']]
        distance = None
        if plans:
            sample = pose_in(t0+interval['end'], plans[-1]['frame'])
            if sample:
                distance = float(np.linalg.norm(sample[0]-np.asarray(plans[-1]['points'][-1])))
        interval.update(command=command, center_cost_range=range_or_none([row['center_cost'] for row in cells]),
                        nearest_lethal_min=range_or_none([row['nearest_lethal_m'] for row in cells]),
                        last_plan_endpoint_distance_m=distance)
        interval['nearest_lethal_min'] = interval['nearest_lethal_min'][0] if interval['nearest_lethal_min'] else None
    if windows is None:
        windows = [(row['start'], row['end']) for row in intervals] or [(0., end_time)]
    window_reports = []
    for start, end in windows:
        selected = [row for row in data['poses'] if start <= row['t'] <= end]
        position = None
        if len(selected) >= 2 and len({row['frame'] for row in selected}) == 1:
            xy = np.array([[row['x'], row['y']] for row in selected])
            position = {'frame': selected[0]['frame'], 'bbox_m': (xy.max(axis=0)-xy.min(axis=0)).tolist(),
                        'net_displacement_m': float(np.linalg.norm(xy[-1]-xy[0])),
                        'pose_difference_length_m': float(np.linalg.norm(np.diff(xy, axis=0), axis=1).sum())}
        gate = [row for row in data['gate'] if start <= row['t'] <= end]
        route = [row for row in routes if start-.5 <= row['t'] <= end]
        cells = [row for row in costmaps if start <= row['t'] <= end]
        window_reports.append({'start': start, 'end': end, 'pose_samples': len(selected), 'position': position,
            'commands': {topic: command_statistics(rows, start, end) for topic, rows in data['commands'].items()},
            'gate_diagnostics': dict(Counter(row['diagnostic'] for row in gate)), 'gate_samples': len(gate),
            'center_cost_range': range_or_none([row['center_cost'] for row in cells]),
            'path_max_cost_range': range_or_none([row['path_max_cost'] for row in route]),
            'path_soft_fraction_range': range_or_none([row['path_soft_fraction'] for row in route]),
            'path_collision_cells': sum(row['path_collision_cells'] for row in route if row['path_collision_cells'] is not None)
                if any(row['path_collision_cells'] is not None for row in route) else None,
            'endpoint_global_cost_range': range_or_none([row['endpoint_global_cost'] for row in route]),
            'route_samples_with_grid': sum(row['path_max_cost'] is not None for row in route)})
    twists = [abs(value) for row in data['poses'] for value in row['twist'] if math.isfinite(value)]
    offsets = [row['bag_stamp']-row['stamp'] for row in data['poses']]
    return {'schema_version': 1, 'analysis_completed': not data['decode_errors'], 'run': data['run'],
            't0_unix': t0, 't0_utc': datetime.fromtimestamp(t0, timezone.utc).isoformat(), 'duration_s': end_time,
            'time_basis': {'origin_topics': ORIGIN_TOPICS, 'poses_costmaps': 'measurement stamp',
                           'commands_logs_plans': 'bag receipt stamp'},
            'options': dict(max_pose_gap=max_pose_gap, max_map_age=max_map_age, causal_maps=causal_maps, max_tf_age=max_tf_age),
            'raw_topics_complete': not check_topics(data['validation']['消息数'], data['validation']['类型'], 'raw'),
            'navigation_topics_complete': not check_topics(data['validation']['消息数'], data['validation']['类型'], 'navigation'),
            'topic_counts': data['validation']['消息数'], 'source_files': data['source_files'],
            'source_hashes_unchanged': data['source_hashes_unchanged'], 'decode_errors': data['decode_errors'],
            'warnings': warnings, 'controller_intervals': intervals, 'unmatched_controller_logs': unmatched,
            'actions': action_transitions(data['actions']), 'windows': window_reports, 'costmaps': costmaps, 'routes': routes,
            'logs': data['logs'], 'gate': data['gate'], 'states': data['states'], 'poses': data['poses'],
            'commands': data['commands'], 'odom_twist_abs_max': max(twists, default=None),
            'odom_receipt_minus_measurement_range_s': range_or_none(offsets),
            'alignment': {'costmaps_with_pose': sum(row['pose_match_age_s'] is not None for row in costmaps),
                          'costmap_count': len(costmaps), 'pose_stamp_regressions': poses.regressions,
                          'ambiguous_tf_edges': [list(edge) for edge in sorted(transforms.ambiguous)]},
            'boundary': 'Recorded spatial/time association, not controller-internal inputs. Nearest map matching may use '
                        'a later sample; signed map_dt_s is retained. Distances are to recorded grid-cell centres. '
                        'Pose differences are not independent motion ground truth; no obstacle identity or safety acceptance.'}
