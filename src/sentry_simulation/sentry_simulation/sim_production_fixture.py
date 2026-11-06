#!/usr/bin/env python3
"""Own a PTY peer and installed bridge, then start static-map Nav2 after a fixed baseline.

The executor receives only CRC-validated A1 bytes, never a copy of the gate topic.
The peer publishes B3 heartbeats; it does not simulate measured B4 velocity feedback.
"""
import importlib.util
import json
import math
import os
from pathlib import Path
import pty
import signal
import struct
import subprocess
import time
import tty

from ament_index_python.packages import get_package_prefix, get_package_share_directory
import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from std_msgs.msg import Bool
from sentry_simulation.production_map import write_map
from sentry_config import resolve


def yaw(message):
    q = message.pose.pose.orientation
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class Fixture(Node):
    def __init__(self):
        super().__init__('sim_production_fixture')
        self.output = Path(self.declare_parameter('output_dir', '').value)
        self.radius = float(self.declare_parameter('robot_radius', .361).value)
        self.entry_bundle=self.declare_parameter('entry_bundle','').value
        self.bound_bundle=self.entry_bundle
        self.plan=None
        if self.entry_bundle:
            from sentry_config.plan import load_bundle
            self.plan=load_bundle(self.entry_bundle)
            if self.plan.document['request']['robot_radius']!=self.radius:
                raise ValueError('Fixture radius differs from fixed plan')
        self.tuning = None if self.plan else resolve('production_sim')
        self.children, self.logs = {}, []
        self.master = self.slave = None
        self.history, self.counts = [], {0xA1: 0, 0xA2: 0, 0xA3: 0}
        self.next_heartbeat, self.last_wire = 0., float('-inf')
        self.heartbeat, self.pending = True, b''
        self.gt, self.odom, self.baseline = None, None, []
        self.started = time.monotonic()
        helper = Path(__file__).with_name('fake_lower_computer.py')
        if not helper.exists():
            helper = Path(__file__).parents[2] / 'sentry_bridge/test/fake_lower_computer.py'
        spec = importlib.util.spec_from_file_location('production_lower', helper)
        self.lower = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(self.lower)
        self.parser = self.lower.Parser()
        self.wire_pub = self.create_publisher(Twist, '/sim/serial_cmd_vel', 10)
        self.create_subscription(Bool, '/sim/serial_peer/heartbeat', self.set_heartbeat, 10)
        self.create_subscription(Odometry, '/sim/odometry_gt', self.on_gt, qos_profile_sensor_data)
        self.create_subscription(Odometry, '/odom', self.on_odom, qos_profile_sensor_data)
        try:
            self.master, self.slave = pty.openpty()
            tty.setraw(self.slave)
            os.set_blocking(self.master, False)
            device = os.ttyname(self.slave)
            binary = Path(get_package_prefix('sentry_bridge')) / 'lib/sentry_bridge/sentry_bridge_node'
            bridge_parameters = [] if self.plan else [argument for name, value in self.tuning.node_parameters('bridge').items()
                                 for argument in ('-p', f'{name}:={value}')]
            if self.entry_bundle:
                from sentry_config.plan import load_bundle,materialize
                from sentry_config.resources import bind_resource
                parent=load_bundle(self.entry_bundle)
                bound=bind_resource(parent,'pty',path=device,producer='sim_production_fixture',
                                    evidence={'pid':os.getpid(),'allocated_at':time.monotonic_ns()})
                self.bound_bundle=str(materialize(bound,self.output/'pty_bound'))
                self.start('bridge',['ros2','launch','sentry_bringup','planned_entry.launch.py',
                    'bundle:='+self.bound_bundle,'stage:=bridge','attempt_dir:='+str(self.output/'bridge_attempt')])
            else:
                self.start('bridge', [str(binary), '--ros-args', '-p', 'use_sim_time:=true',
                    '-p', 'use_serial:=true', '-p', 'mock_serial:=false', '-p', 'device_name:=' + device,
                    *bridge_parameters, '-r', 'cmd_vel:=/cmd_vel_safe_sim',
                    '-r', 'serial/gimbal_joint_state:=/sim/unused_gimbal_feedback'])
            self.timer = self.create_timer(.005, self.tick, clock=Clock(clock_type=ClockType.STEADY_TIME))
        except BaseException:
            self.close()
            raise

    def start(self, role, command):
        log = (self.output / (role + '.log')).open('w')
        self.logs.append(log)
        child = subprocess.Popen(command, stdout=log, stderr=log, start_new_session=True)
        self.children[role] = child
        self.history.append(dict(role=role, pid=child.pid, command=command))
        self.save()

    def save(self):
        (self.output / 'fixture.json').write_text(json.dumps(dict(processes=self.history,
            counts=self.counts, robot_radius=self.radius, body_profile='nominal_520',
            command_timeout_s=self.plan.document['processes']['bridge']['nodes']['/sentry_bridge']['cmd_vel_timeout_s'] if self.plan else self.tuning.values['execution.command_timeout_s'],
            tuning={'semantic_sha256':self.plan.semantic_sha256,'bundle':self.bound_bundle} if self.plan else self.tuning.report(), protocol_version=3,
            boundary='PTY software integration; no MCU sampling, motor dynamics, or real obstacle acceptance.'), indent=2) + '\n')

    def set_heartbeat(self, msg):
        self.heartbeat = msg.data

    def on_gt(self, msg):
        self.gt = msg

    def map_world(self):
        """Capture the same world as Gazebo; never reopen it after checking its hash."""
        from sentry_config.plan import sha256, stable_read
        if self.plan is None:
            path = Path(get_package_share_directory('sentry_simulation')) / 'worlds/height_gate_test.sdf'
            return path, stable_read(path)
        from sentry_config.resources import bind_values
        resources = self.plan.document['resources']
        world = resources['simulation_world']
        if world['kind'] not in ('file', 'reference'):
            raise ValueError('Simulation map requires a fixed world resource')
        path = Path(bind_values('resource://simulation_world', resources, self.entry_bundle, require_bound=True))
        raw = stable_read(path)
        if sha256(raw) != world['sha256']:
            raise ValueError('Referenced resource changed: simulation_world')
        return path, raw

    def on_odom(self, msg):
        self.odom = msg
        if self.gt is None or 'navigation' in self.children:
            return
        gt = self.gt
        dt = abs((msg.header.stamp.sec - gt.header.stamp.sec)
                 + (msg.header.stamp.nanosec - gt.header.stamp.nanosec) * 1e-9)
        if dt > .15:
            return
        angle = yaw(msg) - yaw(gt)
        c, s = math.cos(angle), math.sin(angle)
        op, gp = msg.pose.pose.position, gt.pose.pose.position
        transform = (angle, op.x - (c * gp.x - s * gp.y), op.y - (s * gp.x + c * gp.y))
        if not all(math.isfinite(v) for v in transform):
            raise RuntimeError('invalid initial map transform')
        self.baseline.append(transform)
        if len(self.baseline) < 15:
            return
        recent = self.baseline[-15:]
        if any(max(row[i] for row in recent) - min(row[i] for row in recent) > .01 for i in range(3)):
            return
        transform = tuple(sum(row[i] for row in recent) / len(recent) for i in range(3))
        world, world_bytes = self.map_world()
        map_file = write_map(world, self.output, *transform, world_bytes=world_bytes)
        if self.entry_bundle:
            from sentry_config.plan import load_bundle,materialize
            from sentry_config.resources import bind_resource
            bound=bind_resource(load_bundle(self.bound_bundle),'map_yaml',path=map_file,
                producer='sim_production_fixture',evidence={'baseline':transform,'samples':15,'pid':os.getpid()})
            self.bound_bundle=str(materialize(bound,self.output/'map_bound'))
            self.start('navigation',['ros2','launch','sentry_bringup','planned_entry.launch.py',
                'bundle:='+self.bound_bundle,'stage:=navigation','attempt_dir:='+str(self.output/'navigation_attempt')])
        else:
            self.start('navigation', ['ros2', 'launch', 'sisyphus_nav', 'sisyphus_bringup.launch.py',
                'use_sim_time:=true', 'start_localization:=false', 'start_odom_bridge:=false',
                'start_robot_state_publisher:=false', 'start_terrain_obstacles:=true',
                'start_map_server:=true', 'map:=' + str(map_file), 'lidar_mount:=inverted_520',
                'legacy_nav_validation:=true', 'robot_radius:=' + str(self.radius), 'use_rviz:=false'])
        self.get_logger().info('Static map and terrain_static Nav2 started; startup inhibit remains set.')

    def tick(self):
        for role, child in self.children.items():
            if child.poll() is not None:
                raise RuntimeError(role + ' exited unexpectedly: ' + str(child.returncode))
        if 'navigation' not in self.children and time.monotonic() - self.started > 120:
            raise RuntimeError('no stationary localization baseline within 120 s')
        try:
            self.parser.feed(os.read(self.master, 65536))
        except BlockingIOError:
            pass
        for header, payload in self.parser.parse():
            if header in self.counts:
                self.counts[header] = (self.counts[header] + 1) & 0xffff
            if header == 0xA1:
                values = struct.unpack('<fff', payload)
                command = Twist()
                if all(math.isfinite(v) for v in values):
                    command.linear.x, command.linear.y, command.angular.z = values
                    self.last_wire = time.monotonic()
                self.wire_pub.publish(command)
        now = time.monotonic()
        if now >= self.next_heartbeat:
            if self.heartbeat:
                self.pending += self.lower.seal(0xB3, struct.pack('<BBHHH', 3, 0, *self.counts.values()))
            self.next_heartbeat = now + .02
            if now - self.last_wire > .1:
                self.wire_pub.publish(Twist())
        if self.pending:
            try:
                count = os.write(self.master, self.pending)
                self.pending = self.pending[count:]
            except BlockingIOError:
                pass
            if len(self.pending) > 4096:
                raise RuntimeError('PTY peer output is not being consumed')

    def close(self):
        handlers={sig:signal.signal(sig,signal.SIG_IGN) for sig in (signal.SIGINT,signal.SIGTERM)}
        try:self._close_owned()
        finally:
            for sig,handler in handlers.items():signal.signal(sig,handler)

    def _close_owned(self):
        for role, child in reversed(list(self.children.items())):
            if child.poll() is None:
                os.killpg(child.pid, signal.SIGINT)
                try:
                    child.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    os.killpg(child.pid, signal.SIGTERM)
                    try:
                        child.wait(timeout=3)
                    except subprocess.TimeoutExpired:
                        os.killpg(child.pid, signal.SIGKILL)
                        child.wait(timeout=3)
            for entry in self.history:
                if entry['pid'] == child.pid:
                    entry['exit_code'] = child.returncode
        self.children.clear()
        for fd in (self.master, self.slave):
            if fd is not None:
                os.close(fd)
        self.master = self.slave = None
        for log in self.logs:
            log.close()
        self.save()


def main():
    rclpy.init()
    fixture = None
    try:
        fixture = Fixture()
        rclpy.spin(fixture)
    except KeyboardInterrupt:
        pass
    finally:
        if fixture is not None:
            fixture.close()
            fixture.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
