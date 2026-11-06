#!/usr/bin/env python3
"""Real PTY regression: a blocked ROS publication must not stall serial I/O.

Only the child bridge loads the test shim. Independent DDS domain, unique
namespace and an automatically allocated PTY keep all commands off real robots.
The shim reproduces an occupied publication call, not the internal DDS cause.
"""
import importlib.util
import json
import os
from pathlib import Path
import pty
import re
import signal
import struct
import subprocess
import time
import tty
import uuid

os.environ["ROS_LOCALHOST_ONLY"] = "1"

import pytest
import rclpy
from ament_index_python.packages import get_package_prefix
from autoaim_msgs.msg import GimbalCmd, GimbalState
from geometry_msgs.msg import Twist
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import JointState
from sentry_interfaces.msg import BridgeStatus, HealthState
from std_msgs.msg import Bool
from std_srvs.srv import Trigger

SPEC = importlib.util.spec_from_file_location(
    "publish_isolation_fake", Path(__file__).with_name("fake_lower_computer.py"))
fake = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(fake)


class Peer:
    def __init__(self, root, target, frozen_clock):
        self.root = root
        self.frozen_clock = frozen_clock
        self.context = Context()
        domain = int(os.environ.get("SENTRY_PUBLISH_TEST_DOMAIN_ID", "89"))
        self.context.init(domain_id=domain)
        self.namespace = "bridge_publish_test_" + uuid.uuid4().hex[:12]
        self.node = rclpy.create_node("peer", namespace=self.namespace, context=self.context)
        self.executor = SingleThreadedExecutor(context=self.context)
        self.executor.add_node(self.node)
        self.status = None
        self.status_received = 0.0
        self.statuses = []
        self.health_states = []
        self.joints = []
        self.gimbals = []
        self.node.create_subscription(BridgeStatus, "sentry_bridge/status", self.on_status, 10)
        self.node.create_subscription(HealthState, "sentry_bridge/status/state",
                                      self.health_states.append, 100)
        self.node.create_subscription(JointState, "serial/gimbal_joint_state",
                                      lambda msg: self.joints.append((time.time(), msg)), 100)
        self.node.create_subscription(GimbalState, "gimbal/state",
                                      lambda msg: self.gimbals.append((time.time(), msg)), 100)
        self.cmd_pub = self.node.create_publisher(Twist, "cmd_vel", 10)
        self.gimbal_pub = self.node.create_publisher(GimbalCmd, "gimbal/cmd", 10)
        self.permit_pubs = [self.node.create_publisher(Bool, name, 10) for name in
                            ("decision/gimbal_permit", "decision/fire_permit")]
        self.clock_pub = self.node.create_publisher(Clock, "clock", 10)
        self.reset = self.node.create_client(Trigger, "sentry_bridge/reset_link_status")
        self.master, self.slave = pty.openpty()
        tty.setraw(self.slave)
        os.set_blocking(self.master, False)
        self.device = root / "serial"
        self.device.symlink_to(os.ttyname(self.slave))
        self.uplink_period = 0.01
        self.parser = fake.Parser()
        self.frames = {header: [] for header in (0xA1, 0xA2, 0xA3)}
        self.counts = {header: 0 for header in self.frames}
        self.last_rx = {}
        self.observed_timeouts = 0
        self.injected_flags = 0
        self.uplink_headers = {0xB1, 0xB2, 0xB3, 0xB4}
        self.command = 0.3
        self.next_command = self.next_uplink = 0.0
        self.proc = None
        self.log = open(root / "bridge.log", "w")
        self.target = "/rosout" if target == "rosout" else f"/{self.namespace}/{target}"
        self.environment = dict(os.environ, ROS_DOMAIN_ID=str(domain), ROS_LOCALHOST_ONLY="1",
                                SENTRY_TEST_BLOCK_TOPIC=self.target,
                                SENTRY_TEST_BLOCK_DIRECTORY=str(root))

    def start(self):
        shim = Path(os.environ["SENTRY_BRIDGE_PUBLISH_BLOCKER"])
        assert shim.is_file(), f"build the test-only publish blocker first: {shim}"
        binary = os.environ.get("SENTRY_BRIDGE_TEST_EXECUTABLE") or str(
            Path(get_package_prefix("sentry_bridge")) / "lib/sentry_bridge/sentry_bridge_node")
        self.environment["LD_PRELOAD"] = str(shim)
        self.proc = subprocess.Popen([
            binary, "--ros-args", "-r", f"__ns:=/{self.namespace}",
            "-r", f"/clock:=/{self.namespace}/clock",
            "-p", "use_serial:=true", "-p", "mock_serial:=false",
            "-p", f"device_name:={self.device}",
            "-p", f"use_sim_time:={str(self.frozen_clock).lower()}"],
            env=self.environment, stdout=self.log, stderr=self.log, start_new_session=True)
        self.until(lambda: self.status is not None and self.status.online and
                   not self.status.degraded and self.frames[0xA1] and
                   abs(struct.unpack("<fff", self.frames[0xA1][-1][1])[0] - 0.3) < 1e-5 and
                   self.frames[0xA3] and self.frames[0xA3][-1][1] == b"\x01\x01")
        if self.frozen_clock:
            self.until(lambda: self.status.header.stamp.sec == 10)
        self.observed_timeouts = 0

    def on_status(self, msg):
        self.status = msg
        self.status_received = time.monotonic()
        self.statuses.append((time.time(), msg))

    def step(self):
        assert self.proc.poll() is None, "bridge exited unexpectedly"
        now = time.monotonic()
        try:
            self.parser.feed(os.read(self.master, 8192))
        except BlockingIOError:
            pass
        for header, payload in self.parser.parse():
            if header in self.frames:
                self.frames[header].append((now, payload))
                self.counts[header] = (self.counts[header] + 1) & 0xFFFF
                self.last_rx[header] = now
        flags = 0
        for header, stamp in self.last_rx.items():
            if now - stamp >= fake.TIMEOUT_S[header]:
                flags |= {0xA1: 1, 0xA2: 2, 0xA3: 4}[header]
        self.observed_timeouts |= flags
        if now >= self.next_uplink:
            # Valid B1/B2/B3/B4, with B3 updated independently even while ROS is blocked.
            payloads = {
                0xB1: struct.pack("<ffffff", 1, 0, 0, 0, 0.25, -0.1),
                0xB2: struct.pack("<fH", 20, 4),
                0xB3: struct.pack("<BBHHH", 3, flags | self.injected_flags,
                                  *self.counts.values()),
                0xB4: struct.pack("<ffffB", 0, 0, 0, 0.4, 0),
            }
            uplink = b"".join(fake.seal(header, payload) for header, payload in payloads.items()
                              if header in self.uplink_headers)
            assert os.write(self.master, uplink) == len(uplink)
            self.next_uplink = now + self.uplink_period
        if now >= self.next_command:
            if self.frozen_clock:
                clock = Clock()
                clock.clock.sec = 10  # Deliberately paused ROS time, not wall time.
                self.clock_pub.publish(clock)
            if self.command is not None:
                command = Twist()
                command.linear.x = self.command
                self.cmd_pub.publish(command)
                gimbal = GimbalCmd()
                gimbal.yaw, gimbal.pitch = 0.25, -0.1
                gimbal.control = gimbal.fire_advice = True
                self.gimbal_pub.publish(gimbal)
                for publisher in self.permit_pubs:
                    publisher.publish(Bool(data=True))
            self.next_command = now + 0.02
        for _ in range(4):
            self.executor.spin_once(timeout_sec=0.0)
        time.sleep(0.001)

    def until(self, predicate, timeout=6.0):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            self.step()
            if predicate():
                return
        raise AssertionError(f"condition timed out; status={self.status}")

    def close(self):
        # Also release a blocked callback if an assertion or setup failed.
        (self.root / "release").touch()
        try:
            if self.proc is not None:
                if self.proc.poll() is None:
                    os.killpg(self.proc.pid, signal.SIGINT)
                try:
                    self.proc.wait(timeout=6)
                except subprocess.TimeoutExpired:
                    os.killpg(self.proc.pid, signal.SIGKILL)
                    self.proc.wait(timeout=3)
                    raise AssertionError("bridge did not stop after releasing the publication")
                assert self.proc.returncode == 0, "bridge failed during teardown"
        finally:
            (self.root / "wire.json").write_text(json.dumps({
                "target": self.target, "frozen_clock": self.frozen_clock,
                "observed_timeouts": self.observed_timeouts,
                "frames": {hex(h): [(t, p.hex()) for t, p in rows]
                           for h, rows in self.frames.items()},
            }, indent=2))
            self.executor.shutdown()
            self.node.destroy_node()
            self.context.shutdown()
            os.close(self.master)
            os.close(self.slave)
            self.log.close()


@pytest.mark.parametrize("target,frozen_clock", [
    ("serial/gimbal_joint_state", False),
    ("sentry_bridge/status", False),
    ("gimbal/state", True),
    ("rosout", False),
])
def test_publish_wait_preserves_serial_and_fails_closed(tmp_path, target, frozen_clock):
    peer = Peer(tmp_path, target, frozen_clock)
    try:
        peer.start()
        armed_wall = time.time()
        (tmp_path / "arm").touch()
        if target == "rosout":
            # Force an I/O-originated protocol error log, not just a normal topic publish.
            peer.injected_flags = 0x80
        peer.until(lambda: (tmp_path / "entered").exists())
        started = time.monotonic()
        peer.command = 0.6  # A new input must still be accepted during the blocked publish.
        stopped = None
        while time.monotonic() - started < 1.0:
            elapsed = time.monotonic() - started
            if elapsed >= 0.2 and stopped is None:
                peer.command = None
                stopped = time.monotonic()
            peer.injected_flags = 4 if 0.3 < elapsed < 0.4 else 0
            peer.step()
        ended = time.monotonic()
        (tmp_path / "release").touch()
        peer.until(lambda: (tmp_path / "leaving").exists())
        peer.until(lambda: peer.status is not None and peer.status_received > ended and
                   "current_timeout_flags=0x00" in peer.status.diagnostic and
                   "history_timeout_flags=0x00" not in peer.status.diagnostic)

        metrics = {}
        for header in (0xA1, 0xA2, 0xA3):
            rows = [(t, p) for t, p in peer.frames[header] if started <= t <= ended]
            # Include both ends: no observations must not masquerade as zero max gap.
            times = [started] + [t for t, _ in rows] + [ended]
            gap = max(b - a for a, b in zip(times, times[1:]))
            metrics[hex(header)] = {"count": len(rows), "max_gap_s": gap}
        (tmp_path / "metrics.json").write_text(json.dumps(metrics, indent=2))
        for header, minimum in ((0xA1, 35), (0xA2, 70), (0xA3, 14)):
            assert metrics[hex(header)]["count"] >= minimum, (
                f"{hex(header)} stopped during publish: {metrics}")
            assert metrics[hex(header)]["max_gap_s"] < fake.TIMEOUT_S[header], (
                f"wire watchdog exceeded: {metrics}")
        assert peer.observed_timeouts == 0, "the peer observed a real downlink timeout"
        assert not (tmp_path / "expired").exists(), "shim timed out instead of being released"
        during = [struct.unpack("<fff", p)[0] for t, p in peer.frames[0xA1]
                  if started + 0.06 < t < stopped]
        assert during and all(abs(v - 0.6) < 1e-5 for v in during), "input callback starved"
        for header in (0xA1, 0xA2, 0xA3):
            deadline = stopped + (0.58 if header == 0xA3 else 0.28)
            expired = [p for t, p in peer.frames[header] if deadline < t < ended]
            assert expired, f"no expired-command observations for {hex(header)}"
            if header == 0xA1:
                assert all(struct.unpack("<fff", p) == (0, 0, 0) for p in expired)
            elif header == 0xA2:
                assert all(p[8:] == b"\x00\x00" for p in expired)
                assert all(abs(struct.unpack("<ff", p[:8])[0] - 0.25) < 1e-5 for p in expired)
            else:
                assert all(p == b"\x00\x00" for p in expired)

        expected_history = "0x84" if target == "rosout" else "0x04"
        assert peer.status.degraded
        assert f"history_timeout_flags={expected_history}" in peer.status.diagnostic
        for name in ("ros_overwrite_b1", "ros_overwrite_b4"):
            match = re.search(rf"{name}=(\d+)", peer.status.diagnostic)
            assert match and int(match.group(1)) > 0, "blocked publications must coalesce"
        if target in ("serial/gimbal_joint_state", "gimbal/state"):
            samples = peer.gimbals if target == "gimbal/state" else peer.joints
            peer.until(lambda: any(arrived > armed_wall + 0.8 for arrived, _ in samples))
            if frozen_clock:
                assert all(msg.header.stamp.sec == 10 for _, msg in samples[-5:])
            else:
                assert any(arrived - (msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9)
                           > 0.8 for arrived, msg in samples), "delayed sample was re-stamped"

        if target == "sentry_bridge/status":
            delayed = [msg for arrived, msg in peer.statuses
                       if arrived - (msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9) > 0.8]
            assert delayed, "the status publication was not actually delayed"
            status = delayed[0]
            matching = lambda: [state for state in peer.health_states
                                if state.header.stamp == status.header.stamp and
                                state.detail == status.diagnostic]
            peer.until(lambda: bool(matching()))
            state = matching()[0]
            assert state.healthy == (status.online and not status.degraded)
            assert state.degraded == status.degraded
            assert state.flags == 0, "post-wait flags were mixed into the pre-wait status snapshot"

        peer.until(peer.reset.service_is_ready)
        response = peer.reset.call_async(Trigger.Request())
        peer.until(response.done)
        assert response.result().success, response.result().message
        peer.until(lambda: not peer.status.degraded)
        assert f"history_timeout_flags={expected_history}" in peer.status.diagnostic
        if frozen_clock:
            # Independent B2/B3 receive-age budgets also expire with /clock paused;
            # continuing B1/B4 must not keep the physical link or bullet speed fresh.
            peer.uplink_headers = {0xB1, 0xB4}
            peer.until(lambda: not peer.status.online and "b2_stale" in peer.status.diagnostic
                       and peer.gimbals[-1][1].bullet_speed == 0.0)
            assert peer.status.header.stamp.sec == 10
            peer.until(peer.reset.service_is_ready)
            refused = peer.reset.call_async(Trigger.Request())
            peer.until(refused.done)
            assert not refused.result().success
    finally:
        peer.close()
