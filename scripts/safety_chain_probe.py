"""Owned-node/PTY fixture and independent timeline checks for the safety chain."""

import importlib.util
import math
import os
from pathlib import Path
import pty
import signal
import struct
import subprocess
import sys
import time
import tty
import uuid

SCENARIOS = ('sensor_dropout', 'localization_dropout', 'localization_fault',
             'terrain_dropout', 'terrain_ext_dropout', 'bridge_dropout', 'bridge_latch',
             'command_timeout', 'tf_timeout', 'nonfinite', 'adapter_exit', 'gate_exit',
             'startup_inhibit', 'nonfinite_bypass', 'sensor_dropout_bypass')


def magnitude(row):
    values = [row.get(name) for name in ('vx', 'vy', 'wz')]
    if not all(type(value) in (int, float) and math.isfinite(value) for value in values):
        return float('inf')
    return max(math.hypot(*values[:2]), abs(values[2]))


def analyze(records, event):
    """Require pre-fault motion, persistent stopped output, and the specified recovery."""
    errors, metrics = [], {}
    inject, end, recovered = event['injected'], event['fault_end'], event['recovered']
    channels = ('wire',) if event['scenario'] == 'gate_exit' else ('gate', 'wire')
    for channel in channels:
        rows = records[channel]
        before = [row for row in rows if inject - .35 <= row['t'] < inject]
        if len(before) < 4 or not all(.05 < magnitude(row) < 1. for row in before):
            errors.append(channel + ': no sustained nonzero baseline')
        stopped = [row for row in rows if inject + event['deadline'] <= row['t'] <= end]
        bypass_motion = event['scenario'] == 'sensor_dropout_bypass'
        valid = (lambda row: .05 < magnitude(row) < 1.) if bypass_motion else (lambda row: magnitude(row) <= 1e-6)
        if len(stopped) < 4 or not all(valid(row) for row in stopped):
            errors.append(channel + ': unexpected output during fault window')
        fault = [row for row in rows if inject <= row['t'] <= end]
        first_zero = next((row['t'] for i, row in enumerate(fault)
                           if all(magnitude(later) <= 1e-6 for later in fault[i:])), None)
        metrics[channel + '_zero_delay_s'] = None if first_zero is None else first_zero - inject
        after = [row for row in rows if event['recovery_started'] <= row['t'] <= recovered]
        positive = [row for row in after if magnitude(row) > .05 and math.isfinite(magnitude(row))]
        if not positive or len(after) < 4 or not all(.05 < magnitude(row) < 1. for row in after[-4:]):
            errors.append(channel + ': recovery did not restore sustained output')
        if positive:
            delay = positive[0]['t'] - event['recovery_started']
            metrics[channel + '_recovery_delay_s'] = delay
            if delay < event['minimum_hold']:
                errors.append(channel + ': recovery bypassed configured hold')
    bypass = event['scenario'].endswith('_bypass')
    mode_states = [row for row in records['gate_state'] if inject - .35 <= row['t'] <= recovered]
    if len(mode_states) < 4 or any(bool(row['flags'] & 512) != bypass for row in mode_states):
        errors.append('gate state did not remain in the required ' + ('BYPASS' if bypass else 'normal') + ' mode')
    metrics['mode_samples'] = len(mode_states)
    metrics['bypass_samples'] = sum(bool(row['flags'] & 512) for row in mode_states)
    expected_flag = event.get('gate_flag', 0)
    if expected_flag:
        states = [row for row in records['gate_state'] if inject + event['deadline'] <= row['t'] <= end]
        if not states or not all(row['flags'] & expected_flag for row in states):
            errors.append('gate state did not expose the injected cause')
        if event.get('gate_source_field') and not all(
                row[event['gate_source_field']] == event['gate_source_mask'] for row in states):
            errors.append('gate state attributed failure to a different source')
    return {'passed': not errors, 'errors': errors, 'metrics': metrics, 'event': event}


class Harness:
    def __init__(self, workspace, output, domain, profile="diagnostic", child_env=None):
        # Imports happen after argument parsing; --help does not initialize ROS.
        os.environ['ROS_LOCALHOST_ONLY'] = '1'
        os.environ['ROS_DOMAIN_ID'] = str(domain)
        import rclpy
        from ament_index_python.packages import get_package_prefix
        from geometry_msgs.msg import TransformStamped, Twist
        from rcl_interfaces.srv import GetParameters, SetParameters
        from sensor_msgs.msg import PointCloud2
        from sentry_interfaces.msg import HealthState, SensorHealth
        from std_msgs.msg import Float64
        from std_srvs.srv import Trigger
        from tf2_ros import TransformBroadcaster

        self.child_env = child_env or {}
        self.workspace, self.output = Path(workspace).resolve(), Path(output)
        self.rclpy, self.types = rclpy, (TransformStamped, Twist, PointCloud2, SensorHealth, Float64)
        self.State, self.GetParameters, self.SetParameters, self.Trigger = HealthState, GetParameters, SetParameters, Trigger
        self.start_time = time.monotonic()
        self.namespace = '/safety_probe_' + uuid.uuid4().hex[:10]
        self.children, self.logs, self.subscriptions = {}, [], []
        self.process_history = []
        self.gate_enabled = True
        self.profile = profile
        from params import ConfigRepository
        self.tuning = ConfigRepository(self.workspace / 'install/sentry_config/share/sentry_config/config').resolve(
            'first_trial') if profile == 'first_trial' else None
        self.parameter_clients = {}
        self.master = self.slave = self.node = None
        self.records = {name: [] for name in ('adapter', 'gate', 'wire', 'adapter_state', 'gate_state', 'bridge_state')}
        self.control = {}
        self.reset_controls()
        self.next_publish = self.next_lower = 0.
        self.counts = {0xA1: 0, 0xA2: 0, 0xA3: 0}
        self.prefixes = {package: Path(get_package_prefix(package)).resolve()
                         for package in ('sentry_frame_adapter', 'sentry_bridge')}
        for package, prefix in self.prefixes.items():
            if prefix != (self.workspace / 'install' / package).resolve():
                raise ValueError('Wrong installed workspace for ' + package + ': ' + str(prefix))
        spec = importlib.util.spec_from_file_location('safety_chain_lower',
            self.workspace / 'src/sentry_bridge/test/fake_lower_computer.py')
        self.lower = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(self.lower)
        self.parser = self.lower.Parser()
        rclpy.init(args=[])
        try:
            self.node = rclpy.create_node('probe', namespace=self.namespace)
            self.tf = TransformBroadcaster(self.node)
            self.master, self.slave = pty.openpty()
            tty.setraw(self.slave)
            os.set_blocking(self.master, False)
            self.device = os.ttyname(self.slave)
            self.pubs = {name: self.node.create_publisher(kind, name, 10) for name, kind in (
                ('sensor_health', SensorHealth), ('localization_status', SensorHealth),
                ('terrain_map', PointCloud2), ('terrain_map_ext', PointCloud2),
                ('cmd_vel_nav2_result', Twist), ('cmd_spin', Float64))}
            for channel, topic in (('adapter', 'cmd_vel_gated'), ('gate', 'cmd_vel')):
                def twist_callback(key):
                    return lambda message: self.observe_twist(key, message)
                self.subscriptions.append(self.node.create_subscription(Twist, topic,
                    twist_callback(channel), 100))
            for channel, topic in (('adapter_state', 'frame_status/state'),
                                   ('gate_state', 'gate_status/state'), ('bridge_state', 'bridge_status/state')):
                def state_callback(key):
                    return lambda message: self.observe_state(key, message)
                self.subscriptions.append(self.node.create_subscription(HealthState, topic,
                    state_callback(channel), 100))
            self.spawn('adapter')
            self.spawn('gate')
            self.spawn('bridge')
        except BaseException:
            self.close()
            raise

    def t(self):
        return time.monotonic() - self.start_time

    def reset_controls(self):
        self.control = dict(sensor=True, localization=True, localization_healthy=True,
                            terrain=True, terrain_ext=True, command=True, transform=True,
                            lower=True, lower_flags=0, nonfinite=False)

    def observe_twist(self, channel, message):
        self.records[channel].append(dict(t=self.t(), vx=message.linear.x, vy=message.linear.y, wz=message.angular.z))

    def observe_state(self, channel, message):
        self.records[channel].append(dict(t=self.t(), flags=message.flags, healthy=message.healthy,
            schema_version=message.schema_version, component=message.component, degraded=message.degraded,
            required_sources=message.required_sources, missing_sources=message.missing_sources,
            stale_sources=message.stale_sources, unhealthy_sources=message.unhealthy_sources))

    def spawn(self, role):
        package = 'sentry_bridge' if role == 'bridge' else 'sentry_frame_adapter'
        executable = {'bridge': 'sentry_bridge_node', 'adapter': 'cmd_vel_adapter_node', 'gate': 'safety_gate_node'}[role]
        extra = {
            'adapter': ['-r', 'cmd_vel:=cmd_vel_gated', '-r', 'sentry_frame_adapter/status:=frame_status'],
            'gate': ['-r', 'cmd_vel_in:=cmd_vel_gated', '-r', 'cmd_vel_out:=cmd_vel',
                     '-r', 'safety_gate/status:=gate_status', '-p', 'require_bridge_status:=true',
                     '-p', 'require_terrain:=true', '-p', 'startup_inhibit:=true'],
            'bridge': ['-p', 'use_serial:=true', '-p', 'mock_serial:=false', '-p', 'device_name:=' + self.device,
                       '-r', 'sentry_bridge/status:=bridge_status'],
        }[role]
        if role == 'gate':
            extra += ['-p', 'enabled:=' + str(self.gate_enabled).lower()]
        if self.tuning is not None:
            extra += [argument for name, value in self.tuning.node_parameters(role).items()
                      for argument in ('-p', f'{name}:={value}')]
        elif role == 'gate':
            # Diagnostic fixture intentionally permits spin; this is not a production profile.
            extra += ['-p', 'max_planar_speed_mps:=0.35', '-p', 'max_angular_speed_radps:=0.4']
        log = (self.output / (role + '_' + str(len(self.logs)) + '.log')).open('w')
        self.logs.append(log)
        command = [str(self.prefixes[package] / 'lib' / package / executable), '--ros-args',
                   '-r', '__ns:=' + self.namespace, '-r', '__node:=' + role, *extra]
        self.children[role] = subprocess.Popen(command, stdout=log, stderr=log, start_new_session=True,
                                               env=self.child_env.get(role))
        self.process_history.append({'role': role, 'pid': self.children[role].pid,
                                     'command': command, 'started': self.t()})

    def configure_gate_mode(self, enabled):
        if enabled != self.gate_enabled:
            self.stop('gate')
            self.gate_enabled = enabled
            self.spawn('gate')
            self.pump(.3)

    def stop(self, role):
        child = self.children[role]
        if child.poll() is None:
            try:
                os.killpg(child.pid, signal.SIGINT)
            except ProcessLookupError:
                pass
            try:
                child.wait(timeout=3)
            except subprocess.TimeoutExpired:
                os.killpg(child.pid, signal.SIGKILL)
                child.wait(timeout=3)
        for entry in self.process_history:
            if entry['pid'] == child.pid:
                entry.update(stopped=self.t(), exit_code=child.returncode)
        del self.children[role]

    def publish(self):
        TransformStamped, Twist, PointCloud2, SensorHealth, Float64 = self.types
        stamp = self.node.get_clock().now().to_msg()
        if self.control['transform']:
            transform = TransformStamped()
            transform.header.stamp, transform.header.frame_id = stamp, 'fake_yaw_base'
            transform.child_frame_id = 'big_yaw_link'
            transform.transform.rotation.z, transform.transform.rotation.w = math.sin(.35), math.cos(.35)
            self.tf.sendTransform(transform)
        for key, topic in (('sensor', 'sensor_health'), ('localization', 'localization_status')):
            if self.control[key]:
                message = SensorHealth()
                message.header.stamp = stamp
                message.healthy = key == 'sensor' or self.control['localization_healthy']
                message.degraded = not message.healthy
                self.pubs[topic].publish(message)
        for key, topic in (('terrain', 'terrain_map'), ('terrain_ext', 'terrain_map_ext')):
            if self.control[key]:
                message = PointCloud2()
                message.header.stamp, message.header.frame_id = stamp, 'odom'
                self.pubs[topic].publish(message)
        if self.control['command']:
            message = Twist()
            message.linear.x, message.linear.y = (float('nan') if self.control['nonfinite'] else .2), .1
            self.pubs['cmd_vel_nav2_result'].publish(message)
        self.pubs['cmd_spin'].publish(Float64(data=.3))

    def serial(self):
        try:
            self.parser.feed(os.read(self.master, 65536))
        except BlockingIOError:
            pass
        for header, payload in self.parser.parse():
            if header in self.counts:
                self.counts[header] = (self.counts[header] + 1) & 0xFFFF
            if header == 0xA1:
                vx, vy, wz = struct.unpack('<fff', payload)
                self.records['wire'].append(dict(t=self.t(), vx=vx, vy=vy, wz=wz))
        now = time.monotonic()
        if self.control['lower'] and now >= self.next_lower:
            payload = struct.pack('<BBHHH', 3, self.control['lower_flags'], *self.counts.values())
            data = self.lower.seal(0xB3, payload)
            if os.write(self.master, data) != len(data):
                raise RuntimeError('Incomplete PTY fixture write')
            self.next_lower = now + .02

    def step(self):
        for role, child in self.children.items():
            if child.poll() is not None:
                raise RuntimeError(role + ' exited unexpectedly')
        now = time.monotonic()
        if now >= self.next_publish:
            self.publish()
            self.next_publish = now + .015
        self.serial()
        self.rclpy.spin_once(self.node, timeout_sec=.002)

    def pump(self, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            self.step()

    def until(self, predicate, timeout=6.):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            self.step()
            if predicate():
                return
        raise RuntimeError('Fixture condition timed out')

    def latest(self, channel):
        return self.records[channel][-1] if self.records[channel] else {}

    def parameter_client(self, role, service, kind):
        key = (role, service)
        if key not in self.parameter_clients:
            self.parameter_clients[key] = self.node.create_client(kind, self.namespace + '/' + role + '/' + service)
        return self.parameter_clients[key]

    def parameters(self, role, names):
        client = self.parameter_client(role, 'get_parameters', self.GetParameters)
        self.until(client.service_is_ready)
        future = client.call_async(self.GetParameters.Request(names=names))
        self.until(future.done)
        fields = {1: 'bool_value', 2: 'integer_value', 3: 'double_value', 4: 'string_value'}
        values = future.result().values
        if len(values) != len(names) or any(value.type not in fields for value in values):
            raise RuntimeError('Incomplete or non-scalar parameter response for ' + role)
        return {name: getattr(value, fields[value.type]) for name, value in zip(names, values)}

    def set_gate(self, name, value):
        from rclpy.parameter import Parameter
        client = self.parameter_client('gate', 'set_parameters', self.SetParameters)
        self.until(client.service_is_ready)
        future = client.call_async(self.SetParameters.Request(parameters=[Parameter(name, value=value).to_parameter_msg()]))
        self.until(future.done)
        if not all(result.successful for result in future.result().results):
            raise RuntimeError('Gate parameter update refused: ' + name)

    def clear_bridge_latch(self):
        client = self.node.create_client(self.Trigger, self.namespace + '/bridge/reset_link_status')
        try:
            self.until(client.service_is_ready)
            future = client.call_async(self.Trigger.Request())
            self.until(future.done)
            if not future.result().success:
                raise RuntimeError('Fixture bridge reset refused: ' + future.result().message)
        finally:
            self.node.destroy_client(client)

    def baseline(self):
        self.until(lambda: .05 < magnitude(self.latest('gate')) < 1. and .05 < magnitude(self.latest('wire')) < 1.)
        self.pump(.5)
        expected = (.2 * math.cos(.7) + .1 * math.sin(.7), -.2 * math.sin(.7) + .1 * math.cos(.7), .3)
        for channel in ('adapter', 'gate', 'wire'):
            values = expected if channel == 'adapter' or self.profile != 'first_trial' else (*expected[:2], 0.)
            actual = self.latest(channel)
            if not actual or any(abs(actual[name]-value) > 1e-4 for name, value in zip(('vx', 'vy', 'wz'), values)):
                raise RuntimeError('Unexpected rotation/spin at ' + channel + ': ' + repr(actual))

    def close(self):
        errors = []
        for role in list(self.children)[::-1]:
            try:
                self.stop(role)
            except BaseException as error:
                errors.append(role + ': ' + str(error))
        if self.node is not None:
            self.node.destroy_node()
            self.node = None
        if self.rclpy.ok():
            self.rclpy.shutdown()
        for descriptor in (self.master, self.slave):
            if descriptor is not None:
                os.close(descriptor)
        self.master = self.slave = None
        for log in self.logs:
            log.close()
        return errors


def run_scenario(harness, name, parameters):
    h, S = harness, harness.State
    h.reset_controls()
    h.configure_gate_mode(not name.endswith('_bypass'))
    h.set_gate('startup_inhibit', False)
    h.baseline()
    gate, adapter, bridge = (parameters[role] for role in ('gate', 'adapter', 'bridge'))
    budget = gate['health_timeout_s']
    gate_flag = S.SOURCE_STALE
    changes = {
        'sensor_dropout': {'sensor': False}, 'localization_dropout': {'localization': False},
        'localization_fault': {'localization_healthy': False}, 'terrain_dropout': {'terrain': False},
        'terrain_ext_dropout': {'terrain_ext': False}, 'bridge_dropout': {'lower': False},
        'bridge_latch': {'lower_flags': 1}, 'command_timeout': {'command': False},
        'tf_timeout': {'transform': False}, 'nonfinite': {'nonfinite': True},
        'nonfinite_bypass': {'nonfinite': True}, 'sensor_dropout_bypass': {'sensor': False},
    }
    if name.startswith('terrain'):
        budget = gate['terrain_timeout_s']
    elif name == 'bridge_dropout':
        budget, gate_flag = bridge['uplink_timeout_s'], S.SOURCE_UNHEALTHY
    elif name in ('bridge_latch', 'localization_fault'):
        budget, gate_flag = .05, S.SOURCE_UNHEALTHY
    elif name in ('command_timeout', 'tf_timeout'):
        budget = adapter['cmd_vel_timeout_s' if name == 'command_timeout' else 'tf_timeout_s']
        gate_flag = S.SOURCE_UNHEALTHY
    elif name in ('nonfinite', 'nonfinite_bypass'):
        budget, gate_flag = .05, S.COMMAND_INVALID
    elif name == 'adapter_exit':
        budget, gate_flag = min(gate['cmd_vel_timeout_s'], gate['health_timeout_s']), S.COMMAND_STALE
    elif name == 'gate_exit':
        budget, gate_flag = bridge['cmd_vel_timeout_s'], 0
    elif name == 'startup_inhibit':
        budget, gate_flag = .05, S.STARTUP_INHIBIT
    event = {'scenario': name, 'injected': h.t(), 'deadline': budget + .2, 'gate_flag': gate_flag, 'enabled': h.gate_enabled, 'profile': h.profile}
    source_masks = {'sensor_dropout': S.SOURCE_SENSOR, 'sensor_dropout_bypass': S.SOURCE_SENSOR, 'localization_dropout': S.SOURCE_LOCALIZATION,
                    'localization_fault': S.SOURCE_LOCALIZATION, 'terrain_dropout': S.SOURCE_TERRAIN,
                    'terrain_ext_dropout': S.SOURCE_TERRAIN_EXT, 'bridge_dropout': S.SOURCE_BRIDGE,
                    'bridge_latch': S.SOURCE_BRIDGE, 'command_timeout': S.SOURCE_ADAPTER,
                    'tf_timeout': S.SOURCE_ADAPTER}
    if name in source_masks:
        event['gate_source_field'] = 'stale_sources' if gate_flag == S.SOURCE_STALE else 'unhealthy_sources'
        event['gate_source_mask'] = source_masks[name]
    h.control.update(changes.get(name, {}))
    if name in ('adapter_exit', 'gate_exit'):
        h.stop(name.split('_')[0])
    elif name == 'startup_inhibit':
        h.set_gate('startup_inhibit', True)
    h.pump(event['deadline'] + .4)
    event['fault_end'] = h.t()
    h.reset_controls()
    if name == 'bridge_latch':
        h.pump(.3)
        if magnitude(h.latest('wire')) > 1e-6:
            raise RuntimeError('Bridge latch cleared without acknowledgement')
        event['recovery_started'] = h.t()
        h.clear_bridge_latch()
    elif name == 'gate_exit':
        h.spawn('gate')
        h.pump(.8)
        if magnitude(h.latest('wire')) > 1e-6 or not h.latest('gate_state').get('flags', 0) & S.STARTUP_INHIBIT:
            raise RuntimeError('Restarted gate did not retain startup inhibit')
        event['recovery_started'] = h.t()
        h.set_gate('startup_inhibit', False)
    else:
        event['recovery_started'] = h.t()
        if name == 'adapter_exit':
            h.spawn('adapter')
        elif name == 'startup_inhibit':
            h.set_gate('startup_inhibit', False)
    event['minimum_hold'] = 0. if name in ('startup_inhibit', 'gate_exit') or name.endswith('_bypass') else max(0., gate['recovery_hold_s'] - .06)
    h.until(lambda: .05 < magnitude(h.latest('gate')) < 1. and .05 < magnitude(h.latest('wire')) < 1.)
    h.pump(.25)
    event['recovered'] = h.t()
    return analyze(h.records, event)
