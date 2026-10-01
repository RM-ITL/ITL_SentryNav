"""Independent grid/time arithmetic and serialized SQLite navigation evidence."""

import json
import math
from pathlib import Path
import sqlite3
import subprocess
import sys

import numpy as np
import pytest

ROOT = Path(__file__).parents[3]
sys.path.insert(0, str(ROOT / 'scripts'))
from evidence.navigation_math import Grid, PoseSeries, Transform, TransformSeries, command_statistics, match_grid
from evidence.navigation import read_run, summarize
from bag_contents_test import metadata


def test_rotated_grid_samples_and_unknown_cells_are_not_lethal():
    grid = Grid(1., 1., 'map', 1., Transform(10., 20., math.pi/2),
                np.array([[0, 254], [255, 100]], dtype=np.int16))
    costs, valid = grid.cells([[8.5, 20.5], [8.5, 21.5], [11., 20.], [1e100, 1e100]])
    assert valid.tolist() == [True, True, False, False]
    assert costs[:2].tolist() == [255, 100]
    assert grid.obstacle_centres.shape == (1, 2)
    assert grid.obstacle_centres[0].tolist() == pytest.approx([9.5, 21.5])


def test_transforms_compose_invert_and_expire_without_assuming_identity():
    records = [dict(parent='map', child='odom', stamp=0., static=True, xy_yaw=[10., 20., math.pi/2]),
               dict(parent='odom', child='robot', stamp=2., static=False, xy_yaw=[1., 0., 0.])]
    series = TransformSeries(records, max_age=.5)
    transform = series.lookup('robot', 'map', 2.2)
    assert transform.apply([1., 0.]).tolist() == pytest.approx([10., 22.])
    assert series.lookup('map', 'robot', 2.2).apply([10., 22.]).tolist() == pytest.approx([1., 0.])
    assert series.lookup('robot', 'map', 3.) is None
    assert series.lookup('unknown', 'map', 2.2) is None


def test_conflicting_tf_and_measurement_rewinds_disable_alignment():
    records = [dict(parent='map', child='odom', stamp=0., static=True, xy_yaw=[0., 0., 0.]),
               dict(parent='map', child='odom', stamp=0., static=True, xy_yaw=[1., 0., 0.])]
    assert TransformSeries(records).lookup('odom', 'map', 1.) is None
    rows = [dict(stamp=t, frame='odom', x=t, y=0.) for t in (1., 2., 1.5)]
    assert PoseSeries(rows).at(1.6) is None
    dynamic = [dict(parent='map', child='odom', stamp=2., static=False, xy_yaw=[x, 0., 0.]) for x in (0., 1.)]
    assert TransformSeries(dynamic).lookup('odom', 'map', 2.) is None


def test_pose_interpolation_never_extrapolates_or_bridges_long_gaps():
    rows = [dict(stamp=t, frame='odom', x=t, y=2*t) for t in (1., 1.1, 2.)]
    series = PoseSeries(rows, max_gap=.3)
    assert series.at(1.05)[0].tolist() == pytest.approx([1.05, 2.1])
    assert series.at(.9) is None and series.at(2.1) is None and series.at(1.5) is None


def test_nearest_and_causal_map_policies_expose_future_matching():
    grids = [Grid(t, t, 'map', 1., Transform(), np.zeros((2, 2), dtype=np.int16)) for t in (1., 2.)]
    assert match_grid(grids, 1.8).stamp == 2.
    assert match_grid(grids, 1.8, causal=True).stamp == 1.
    assert match_grid(grids, .9, causal=True) is None
    assert match_grid(grids, 4., maximum_age=.5) is None


def test_command_reversals_ignore_near_zero_and_large_sampling_gaps():
    rows = [dict(t=t, vx=vx, vy=0., wz=0.) for t, vx in [(0., .1), (.1, -.1), (.2, .01), (.3, -.1), (1., .1)]]
    result = command_statistics(rows, 0., 1.)
    assert result['reversals_gt90'] == 1
    assert result['pairs_skipped_for_gap'] == 1
    assert command_statistics([], 0., 1.)['zero_fraction'] is None


def make_recording(root, *, actions=True, unknown_grid_frame=False, bad_cdr=False,
                   empty_frames=False, empty_actions=False):
    from rclpy.serialization import serialize_message
    from geometry_msgs.msg import PoseStamped, TransformStamped, Twist
    from nav_msgs.msg import Odometry, Path as RosPath, OccupancyGrid
    from nav2_msgs.msg import Costmap
    from rcl_interfaces.msg import Log
    from sentry_interfaces.msg import SensorHealth
    from tf2_msgs.msg import TFMessage
    from action_msgs.msg import GoalStatusArray, GoalStatus
    root.mkdir()
    bag = root / 'bag'
    bag.mkdir()
    base = 1_700_000_000
    records = []
    def stamp(message, seconds):
        message.header.stamp.sec = base + int(seconds)
        message.header.stamp.nanosec = int(round((seconds-int(seconds))*1e9))
    def add(t, topic, kind, message):
        records.append((int((base+t)*1e9), topic, kind, serialize_message(message)))
    transform = TransformStamped()
    transform.header.frame_id, transform.child_frame_id, transform.transform.rotation.w = 'map', 'odom', 1.
    stamp(transform, 0.)
    add(0., '/tf_static', 'tf2_msgs/msg/TFMessage', TFMessage(transforms=[transform]))
    static = OccupancyGrid()
    stamp(static, 0.)
    static.header.frame_id, static.info.resolution = 'map', 1.
    static.info.width = static.info.height = 3
    static.info.origin.orientation.w = 1.
    static.data = [0, 0, 100, 0, 0, -1, 0, 0, 0]
    add(0., '/map', 'nav_msgs/msg/OccupancyGrid', static)
    for i in range(31):
        t = i / 10.
        odom = Odometry()
        stamp(odom, t)
        odom.header.frame_id, odom.child_frame_id = '' if empty_frames else 'odom', 'fake_yaw_base'
        odom.pose.pose.position.x = odom.pose.pose.position.y = .5
        odom.pose.pose.orientation.w = 1.
        add(t, '/odom', 'nav_msgs/msg/Odometry', odom)
        cost = Costmap()
        stamp(cost, t)
        cost.header.frame_id = '' if empty_frames else ('missing_frame' if unknown_grid_frame else 'map')
        cost.metadata.resolution = 1.
        cost.metadata.size_x = cost.metadata.size_y = 3
        cost.metadata.origin.orientation.w = 1.
        cost.data = [0, 100, 254, 0, 0, 255, 0, 0, 0]
        for topic in ('/local_costmap/costmap_raw', '/global_costmap/costmap_raw'):
            add(t, topic, 'nav2_msgs/msg/Costmap', cost)
        twist = Twist()
        twist.linear.x = .1 if t < 1.5 else -.1
        for topic in ('/cmd_vel_nav2_result', '/cmd_vel_gated', '/cmd_vel'):
            add(t, topic, 'geometry_msgs/msg/Twist', twist)
        health = SensorHealth(healthy=True, diagnostic='ok')
        stamp(health, t)
        add(t, '/safety_gate/status', 'sentry_interfaces/msg/SensorHealth', health)
    path = RosPath()
    stamp(path, 1.)
    path.header.frame_id = 'map'
    for x in (.5, 1.5, 2.5):
        point = PoseStamped()
        point.pose.position.x, point.pose.position.y, point.pose.orientation.w = x, .5, 1.
        path.poses.append(point)
    add(1., '/plan', 'nav_msgs/msg/Path', path)
    for t, text in [(1., 'Received a goal, begin computing control effort.'), (2., 'Reached the goal!')]:
        add(t, '/rosout', 'rcl_interfaces/msg/Log', Log(name='controller_server', msg=text))
    if actions:
        for t, code in [(.8, 1), (1., 2), (1.1, 2), (2., 4)]:
            status = GoalStatus()
            status.goal_info.goal_id.uuid = [1]*16
            status.status = code
            add(t, '/navigate_to_pose/_action/status', 'action_msgs/msg/GoalStatusArray',
                GoalStatusArray(status_list=[] if empty_actions else [status]))
    with sqlite3.connect(bag / 'bag_0.db3') as db:
        db.execute('CREATE TABLE topics(id INTEGER PRIMARY KEY,name TEXT,type TEXT)')
        db.execute('CREATE TABLE messages(id INTEGER PRIMARY KEY,topic_id INTEGER,timestamp INTEGER,data BLOB)')
        ids = {}
        for timestamp, topic, kind, payload in sorted(records, key=lambda row: row[0]):
            if topic not in ids:
                ids[topic] = len(ids) + 1
                db.execute('INSERT INTO topics VALUES(?,?,?)', (ids[topic], topic, kind))
            if bad_cdr and topic == '/rosout':
                payload = b'broken cdr'
            db.execute('INSERT INTO messages(topic_id,timestamp,data) VALUES(?,?,?)', (ids[topic], timestamp, payload))
    metadata(bag)
    return root


def test_serialized_bag_yields_known_intervals_costs_actions_and_no_source_writes(tmp_path):
    data = read_run(make_recording(tmp_path / 'run'))
    report = summarize(data, [(1., 2.)])
    assert report['analysis_completed'] and report['source_hashes_unchanged']
    assert len(report['controller_intervals']) == 1
    interval = report['controller_intervals'][0]
    assert interval['outcome'] == 'succeeded_log'
    assert interval['command']['reversals_gt90'] == 1
    assert interval['last_plan_endpoint_distance_m'] == pytest.approx(2.)
    assert interval['center_cost_range'] == [0, 0]
    route = report['routes'][0]
    assert route['path_max_cost'] == 254 and route['path_collision_cells'] == 1
    assert route['path_soft_fraction'] == pytest.approx(1/3)
    assert route['endpoint_static_value'] == 100
    assert [row['status'] for row in report['actions'][0]['transitions']] == [1, 2, 4]


def test_missing_action_is_not_reconstructed_from_success_log(tmp_path):
    report = summarize(read_run(make_recording(tmp_path / 'run', actions=False)))
    assert report['actions'] == [] and len(report['controller_intervals']) == 1
    assert any('Action status is absent' in warning for warning in report['warnings'])


def test_unknown_grid_frame_reports_missing_spatial_evidence_not_free_space(tmp_path):
    report = summarize(read_run(make_recording(tmp_path / 'run', unknown_grid_frame=True)), [(1., 2.)])
    assert all(row['center_cost'] is None for row in report['costmaps'])
    assert report['windows'][0]['path_collision_cells'] is None
    assert report['windows'][0]['route_samples_with_grid'] == 0


def test_empty_action_arrays_are_not_reported_as_a_missing_topic(tmp_path):
    report = summarize(read_run(make_recording(tmp_path / 'run', empty_actions=True)))
    assert report['topic_counts']['/navigate_to_pose/_action/status'] == 4
    assert report['actions'] == []
    assert not any('Action status is absent' in warning for warning in report['warnings'])
    assert any('no decoded goal entries' in warning for warning in report['warnings'])


def test_empty_frames_never_supply_identity_or_free_space_evidence(tmp_path):
    report = summarize(read_run(make_recording(tmp_path / 'run', empty_frames=True)), [(1., 2.)])
    assert all(row['center_cost'] is None for row in report['costmaps'])
    assert report['windows'][0]['path_collision_cells'] is None
    assert TransformSeries([]).lookup('', '', 1.) is None
    assert TransformSeries([]).lookup(' ', ' ', 1.) is None


def test_cdr_decode_failure_is_visible_in_analysis_result(tmp_path):
    report = summarize(read_run(make_recording(tmp_path / 'run', bad_cdr=True)))
    assert not report['analysis_completed']
    assert report['decode_errors']


def test_structurally_corrupt_bag_is_rejected_without_reindexing(tmp_path):
    root = make_recording(tmp_path / 'run')
    path = root / 'bag/metadata.yaml'
    path.write_bytes(b'')
    with pytest.raises(ValueError, match='structure is invalid'):
        read_run(root)
    assert path.read_bytes() == b''


def test_render_marks_unknown_cells_separately_from_free_space(tmp_path, monkeypatch):
    monkeypatch.setenv('MPLCONFIGDIR', str(tmp_path / 'matplotlib'))
    import matplotlib
    matplotlib.use('Agg')
    from matplotlib.colors import to_rgba
    from matplotlib.figure import Figure
    from evidence.navigation_report import render

    data = read_run(make_recording(tmp_path / 'run'))
    report = summarize(data, [(1., 2.)])
    output = tmp_path / 'figures'
    output.mkdir()
    saved = Figure.savefig
    unknown_layers = []

    def inspect_figure(figure, path, *args, **kwargs):
        if Path(path).name == 'spatial_01.png':
            axis = figure.axes[0]
            assert 'unknown cells' in [text.get_text() for text in axis.get_legend().get_texts()]
            for image in axis.images:
                if np.allclose(image.cmap(0.), to_rgba('lightgray')):
                    mask = np.ma.getmaskarray(image.get_array())
                    assert not mask[1, 2]  # Unknown cell is visible.
                    assert mask[0, 0]  # Free cell is not painted as unknown.
                    unknown_layers.append(image)
        return saved(figure, path, *args, **kwargs)

    monkeypatch.setattr(Figure, 'savefig', inspect_figure)
    artifacts = render(report, data, output)
    assert len(unknown_layers) == 2  # Static map and local costmap retain unknown cells.
    assert artifacts == ['timeline.png', 'timeline.svg', 'spatial_01.png']
    assert all((output / name).stat().st_size > 0 for name in artifacts)
    assert read_run(data['run'])['source_files'] == data['source_files']


def test_cli_keeps_source_read_only_and_refuses_existing_output(tmp_path):
    root = make_recording(tmp_path / 'run')
    before = read_run(root)['source_files']
    output = tmp_path / 'analysis'
    command = ['bash', str(ROOT / 'nav.sh'), 'analyze-nav', str(root),
               '--output', str(output), '--no-plots', '--window', '1:2']
    result = subprocess.run(command, text=True, capture_output=True, timeout=20)
    assert result.returncode == 0, result.stderr
    assert json.loads(result.stdout)['analysis_completed']
    original_report = (output / 'analysis.json').read_bytes()
    result = subprocess.run(command, text=True, capture_output=True, timeout=20)
    assert result.returncode == 2
    assert (output / 'analysis.json').read_bytes() == original_report
    nested = root / 'analysis'
    command[command.index('--output') + 1] = str(nested)
    result = subprocess.run(command, text=True, capture_output=True, timeout=20)
    assert result.returncode == 2 and not nested.exists()
    assert read_run(root)['source_files'] == before
