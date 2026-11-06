"""Installed preparation + real adapter/gate cold starts; localhost, no bridge/hardware.

This exercises the same prepare_report used by the normal launchers, not a user
plan/generate/build step. Full normal Gazebo entry verification is separate.
Health/TF/commands below are explicitly synthetic and never a vehicle receipt.
"""
import collections
import hashlib
import json
import math
import os
from pathlib import Path
import signal
import shutil
import subprocess
import sys
import time

import yaml

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / 'src/sentry_config/test'))
from parameter_services import ParameterServices

from ament_index_python.packages import get_package_prefix
from geometry_msgs.msg import TransformStamped, Twist
from sentry_interfaces.msg import HealthState, SensorHealth
from std_msgs.msg import Float64
from tf2_ros import TransformBroadcaster

BOOTSTRAP = '''
import json, os, sys
from pathlib import Path
from sentry_config.application import prepare_report
config, directory = map(Path, sys.argv[1:])
report = prepare_report({'entry': 'standalone_frame'}, config_file=config,
                        output=directory / 'bundle')
(directory / 'preparation.json').write_text(json.dumps(report))
os.execvp('ros2', ['ros2', 'launch', 'sentry_bringup', 'planned_entry.launch.py',
    'bundle:=' + str(directory / 'bundle'), 'attempt_dir:=' + str(directory / 'attempt')])
'''


def tree_hashes(directory):
    return {str(p.relative_to(directory)): hashlib.sha256(p.read_bytes()).hexdigest()
            for p in directory.rglob('*') if p.is_file() and '__pycache__' not in p.parts
            and p.suffix != '.pyc'}


def change(path, update):
    document = yaml.safe_load(path.read_text())
    update(document)
    path.write_text(yaml.safe_dump(document, sort_keys=False))


def test_yaml_cold_starts_apply_real_limits_and_keep_faults_closed(tmp_path, monkeypatch):
    monkeypatch.setenv('ROS_LOCALHOST_ONLY', '1')
    monkeypatch.setenv('ROS_DOMAIN_ID', '226')
    monkeypatch.setenv('ROS_LOG_DIR', str(tmp_path / 'ros_logs'))
    config = tmp_path / 'config'
    shutil.copytree(ROOT / 'config', config)
    original_source = tree_hashes(ROOT / 'config')
    # Includes the executable/library bytes and installed factory resources;
    # Python cache writes are immaterial and intentionally excluded.
    fixed = [Path(get_package_prefix(package)) for package in
             ('sentry_config', 'sentry_bringup', 'sentry_frame_adapter')]
    installed_before = {str(p): tree_hashes(p) for p in fixed}
    cli = [sys.executable, '-B', '-m', 'sentry_bringup.plan_cli']
    revisions = [(0.30, 0.4, 0.4), (0.60, 0.7, 0.5), (1.20, 0.9, 0.6)]
    all_results, previous_bundles = [], {}

    for revision, (limit, angular_limit, timeout) in enumerate(revisions):
        def tune(document):
            document['values']['execution'].update(command_timeout_s=timeout)
            document['values']['execution']['gate'] = dict(
                max_planar_speed_mps=limit, max_angular_speed_radps=angular_limit,
                recovery_hold_s=0.2)
        change(config / 'profiles/standalone_frame.yaml', tune)
        directory = tmp_path / ('revision_' + str(revision))
        directory.mkdir()
        child = services = None
        outputs, states = collections.deque(maxlen=2000), collections.deque(maxlen=2000)
        try:
            with (directory / 'launch.log').open('w') as log:
                child = subprocess.Popen(
                    [sys.executable, '-B', '-c', BOOTSTRAP, str(config / 'tuning.yaml'), str(directory)],
                    cwd=directory, stdout=log, stderr=log, start_new_session=True)
            deadline = time.monotonic() + 20
            receipt = directory / 'attempt/receipt.json'
            while time.monotonic() < deadline:
                assert child.poll() is None, (directory / 'launch.log').read_text()
                if receipt.is_file() and len(json.loads(receipt.read_text())['processes']) == 2:
                    break
                time.sleep(.05)
            else:
                raise AssertionError('Installed preparation/owned launch did not complete')
            preparation = json.loads((directory / 'preparation.json').read_text())
            assert preparation['support'] == 'executable'
            assert preparation['plan']['scope'] == 'entry@4'
            assert preparation['configuration']['compiler_origin'] == 'installed'
            assert preparation['configuration']['path'] == str(config / 'tuning.yaml')
            # Standalone retains its bench topic names; /cmd_vel is BEFORE the gate.
            processes = preparation['plan']['processes']
            assert dict(processes['adapter']['remappings'])['cmd_vel'] == '/cmd_vel'
            assert dict(processes['gate']['remappings'])['cmd_vel_in'] == '/cmd_vel'
            assert dict(processes['gate']['remappings'])['cmd_vel_out'] == '/cmd_vel_safe'
            bundle = directory / 'bundle'
            frozen = tree_hashes(bundle)
            services = ParameterServices()
            node = services.node
            subscribers = [
                node.create_subscription(Twist, '/cmd_vel_safe',
                    lambda m: outputs.append((time.monotonic(), m.linear.x, m.linear.y, m.angular.z)), 100),
                node.create_subscription(HealthState, '/safety_gate/status/state',
                    lambda m: states.append((time.monotonic(), m)), 100),
            ]
            command = node.create_publisher(Twist, '/cmd_vel_nav2_result', 10)
            spin = node.create_publisher(Float64, '/cmd_spin', 10)
            health = [node.create_publisher(SensorHealth, topic, 10) for topic in
                      ('/sensor/mid360/health', '/localization/status')]
            transforms = TransformBroadcaster(node)

            def pump(seconds, *, send_command=True, send_spin=True, healthy=True, send_tf=True):
                end, next_publish = time.monotonic() + seconds, 0.0
                while time.monotonic() < end:
                    assert child.poll() is None, (directory / 'launch.log').read_text()
                    if time.monotonic() >= next_publish:
                        stamp = node.get_clock().now().to_msg()
                        if send_tf:
                            tf = TransformStamped()
                            tf.header.stamp, tf.header.frame_id = stamp, 'fake_yaw_base'
                            tf.child_frame_id, tf.transform.rotation.w = 'big_yaw_link', 1.0
                            transforms.sendTransform(tf)
                        for publisher in health:
                            message = SensorHealth()
                            message.header.stamp = stamp
                            message.healthy, message.degraded = healthy, not healthy
                            publisher.publish(message)
                        if send_command:
                            message = Twist()
                            message.linear.x, message.linear.y = .9, 1.2  # norm 1.5
                            message.angular.z = 99.0  # deliberately not the angular source
                            command.publish(message)
                            if send_spin:
                                spin.publish(Float64(data=1.5))
                        next_publish = time.monotonic() + .02
                    services.executor.spin_once(timeout_sec=.005)

            def window(expected, **kwargs):
                start = time.monotonic()
                pump(.5, **kwargs)
                samples = [row[1:] for row in outputs if row[0] >= start]
                health_samples = [state for stamp, state in states if stamp >= start]
                assert len(samples) >= 15 and len(health_samples) >= 15
                # No filtering of bad samples inside the declared steady window.
                assert all(all(math.isfinite(v) and abs(v - e) < 1e-7
                               for v, e in zip(row, expected)) for row in samples), samples
                assert all(not (state.flags & HealthState.BYPASS) for state in health_samples)
                return dict(samples=len(samples), minimum=list(map(min, zip(*samples))),
                            maximum=list(map(max, zip(*samples))), expected=list(expected))

            assert services.get('/safety_gate', 'enabled') is True
            assert services.get('/safety_gate', 'max_planar_speed_mps') == limit
            assert services.get('/safety_gate', 'max_angular_speed_radps') == angular_limit
            for node_name in ('/cmd_vel_adapter', '/safety_gate'):
                assert services.get(node_name, 'cmd_vel_timeout_s') == timeout
            rejected = services.set('/safety_gate', 'max_planar_speed_mps', limit + 1.0)
            assert not rejected.successful
            assert services.get('/safety_gate', 'max_planar_speed_mps') == limit
            pump(2.0)
            assert [info.node_name for info in node.get_publishers_info_by_topic('/cmd_vel_safe')] == ['safety_gate']
            expected = (.6 * limit, .8 * limit, angular_limit)
            limited = window(expected)
            assert all(state.healthy for _, state in list(states)[-15:])
            assert all(state.flags & HealthState.SPEED_LIMITED for _, state in list(states)[-15:])

            # Edits while A is running are only input to the NEXT preparation.
            change(config / 'profiles/standalone_frame.yaml', lambda d:
                   d['values']['execution']['gate'].update(max_planar_speed_mps=limit + .13))
            pump(.3)
            unchanged_live = window(expected)
            assert services.get('/safety_gate', 'max_planar_speed_mps') == limit
            assert tree_hashes(bundle) == frozen

            # An over-limit Nav2 angular.z and spin would both clip to the same
            # limit. Stop spin alone to prove Nav2 angular.z is not a hidden source.
            spin_timeout = services.get('/cmd_vel_adapter', 'spin_timeout_s')
            pump(spin_timeout + .2, send_spin=False)
            stale_spin = window((*expected[:2], 0.0), send_spin=False)
            pump(1.0)
            window(expected)

            # Explicit faults with fixed test budgets, not widened deadlines.
            pump(.3, healthy=False)
            unhealthy = window((0.0, 0.0, 0.0), healthy=False)
            assert all(not state.healthy for _, state in list(states)[-15:])
            pump(1.0)
            window(expected)
            pump(timeout + .2, send_command=False)
            stale_command = window((0.0, 0.0, 0.0), send_command=False)
            pump(1.0)
            window(expected)
            tf_timeout = services.get('/cmd_vel_adapter', 'tf_timeout_s')
            pump(tf_timeout + .2, send_tf=False)
            stale_tf = window((0.0, 0.0, 0.0), send_tf=False)

            snapshot = directory / 'snapshot.json'
            captured = subprocess.run(cli + ['capture', '--plan', str(bundle), '--receipt',
                str(receipt), '--output', str(snapshot), '--total-timeout', '20'],
                cwd=directory, capture_output=True, text=True, timeout=25)
            assert captured.returncode == 0, captured.stdout + captured.stderr
            compared = subprocess.run(cli + ['compare', '--plan', str(bundle), '--receipt',
                str(receipt), '--snapshot', str(snapshot), '--output', str(directory / 'compare.json')],
                cwd=directory, capture_output=True, text=True, timeout=15)
            assert compared.returncode == 0, compared.stdout + compared.stderr
            assert json.loads(compared.stdout)['status'] == 'MATCH_IN_SCOPE'
            all_results.append(dict(limit=limit, angular_limit=angular_limit, timeout=timeout,
                limited=limited, live_after_yaml_edit=unchanged_live, stale_spin=stale_spin,
                unhealthy=unhealthy, stale_command=stale_command, stale_tf=stale_tf,
                read_only_rejected=True,
                semantic_sha256=preparation['semantic_sha256']))
            previous_bundles[bundle] = frozen
        finally:
            if child is not None and child.poll() is None:
                os.killpg(child.pid, signal.SIGINT)
                try:
                    child.wait(timeout=10)
                except subprocess.TimeoutExpired:
                    os.killpg(child.pid, signal.SIGKILL)
                    child.wait(timeout=5)
            if services is not None:
                services.close()
        if receipt.is_file():
            owned = json.loads(receipt.read_text())['processes']
            assert len(owned) == 2 and all(row['exited'] for row in owned.values()), owned
        for path, before in previous_bundles.items():
            assert tree_hashes(path) == before
        assert tree_hashes(ROOT / 'config') == original_source
        assert {str(p): tree_hashes(p) for p in fixed} == installed_before
        (tmp_path / 'runtime_result.json').write_text(json.dumps(dict(
            revisions=all_results, no_manual_plan_generate_build=True,
            installed_files_unchanged=True, factory_source_unchanged=True,
            boundary='Synthetic localhost adapter/gate only; no bridge, physical device, Goal or vehicle.'),
            indent=2) + '\n')
    assert len({row['semantic_sha256'] for row in all_results}) == len(revisions)
