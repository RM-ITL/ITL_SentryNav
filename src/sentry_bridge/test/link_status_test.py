#!/usr/bin/env python3
"""Isolated PTY tests for wire-v3 B3 state, recovery and compatibility."""

import importlib.util
import os
from pathlib import Path
import pty
import signal
import struct
import subprocess
import time
import tty

os.environ["ROS_DOMAIN_ID"] = os.environ.get("SENTRY_LINK_TEST_DOMAIN_ID", "78")
os.environ["ROS_LOCALHOST_ONLY"] = "1"

import pytest
import rclpy
from sentry_interfaces.msg import BridgeStatus, HealthState
from std_srvs.srv import Trigger

SPEC = importlib.util.spec_from_file_location(
    "fake_lower", Path(__file__).with_name("fake_lower_computer.py"))
fake = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(fake)


class LinkPeer:
    def __init__(self, root):
        self.root = root
        self.device = root / "serial"
        self.master = self.slave = None
        self.proc = self.node = None
        self.status = None
        self.health_state = None
        self.counts = {0xA1: 0, 0xA2: 0, 0xA3: 0}
        self.parser = fake.Parser()
        self.log = open(root / "bridge.log", "w+")
        self.make_pty()

    def make_pty(self):
        self.master, self.slave = pty.openpty()
        tty.setraw(self.slave)
        os.set_blocking(self.master, False)
        self.device.unlink(missing_ok=True)
        self.device.symlink_to(os.ttyname(self.slave))

    def start(self):
        self.proc = subprocess.Popen([
            "ros2", "run", "sentry_bridge", "sentry_bridge_node", "--ros-args",
            "-p", "use_serial:=true", "-p", "mock_serial:=false",
            "-p", f"device_name:={self.device}",
            "-p", "uplink_timeout_s:=0.25"],
            stdout=self.log, stderr=self.log, start_new_session=True)
        self.node = rclpy.create_node("link_status_test")
        self.node.create_subscription(BridgeStatus, "sentry_bridge/status", self.on_status, 10)
        self.node.create_subscription(HealthState, "sentry_bridge/status/state", self.on_health_state, 10)
        self.reset = self.node.create_client(Trigger, "/sentry_bridge/reset_link_status")
        self.until(lambda: self.status is not None, flags=None)

    def on_status(self, msg):
        self.status = msg

    def on_health_state(self, msg):
        self.health_state = msg

    def step(self, flags=0, version=3, legacy=False):
        assert self.proc.poll() is None, "bridge exited unexpectedly"
        try:
            data = os.read(self.master, 8192)
            self.parser.feed(data)
            for header, _ in self.parser.parse():
                if header in self.counts:
                    self.counts[header] = (self.counts[header] + 1) & 0xFFFF
        except BlockingIOError:
            pass
        if flags is not None:
            payload = struct.pack("<BBHHH", version, flags, *self.counts.values())
            if legacy:
                payload += bytes(4)
            os.write(self.master, fake.seal(0xB3, payload))
        rclpy.spin_once(self.node, timeout_sec=0.01)
        time.sleep(0.01)

    def until(self, predicate, *, timeout=5.0, **kwargs):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            self.step(**kwargs)
            if predicate():
                return
        diagnostic = self.status.diagnostic if self.status else "no status"
        raise AssertionError(f"condition timed out: {diagnostic}")

    def recover(self, **kwargs):
        self.until(self.reset.service_is_ready, **kwargs)
        future = self.reset.call_async(Trigger.Request())
        self.until(future.done, **kwargs)
        return future.result()

    def diagnostic_has(self, token):
        return self.status is not None and token in self.status.diagnostic

    def close(self):
        try:
            if self.proc is not None:
                if self.proc.poll() is None:
                    os.killpg(self.proc.pid, signal.SIGINT)
                try:
                    self.proc.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    os.killpg(self.proc.pid, signal.SIGKILL)
                    self.proc.wait(timeout=5)
            if self.node is not None:
                self.node.destroy_node()
        finally:
            for fd in (self.master, self.slave):
                if fd is not None:
                    os.close(fd)
            self.log.close()


@pytest.fixture
def peer(tmp_path):
    rclpy.init()
    harness = LinkPeer(tmp_path)
    try:
        harness.start()
        yield harness
    finally:
        harness.close()
        rclpy.shutdown()


def test_startup_needs_b3_and_has_no_legacy_referee_publisher(peer):
    assert not peer.status.online
    assert not peer.recover(flags=None).success
    peer.until(lambda: peer.status.online and not peer.status.degraded)
    assert all(count > 0 for count in peer.counts.values())
    assert peer.node.count_publishers("sentry_cmd") == 0


def test_structured_bridge_reasons_follow_real_pty_protocol_conditions(peer):
    peer.until(lambda: peer.health_state is not None and peer.health_state.healthy)
    assert peer.health_state.schema_version == HealthState.SCHEMA_VERSION
    assert peer.health_state.component == HealthState.COMPONENT_BRIDGE
    assert peer.health_state.flags == 0
    peer.until(lambda: bool(peer.health_state.flags & HealthState.LOWER_COMMAND_TIMEOUT), flags=5)
    assert not peer.health_state.healthy and peer.health_state.degraded
    peer.until(lambda: peer.diagnostic_has('current_timeout_flags=0x00'))
    assert peer.recover().success
    peer.until(lambda: peer.health_state.flags == 0)
    peer.until(lambda: bool(peer.health_state.flags & HealthState.LINK_TIMEOUT), flags=None)
    assert not peer.health_state.healthy
    peer.until(lambda: bool(peer.health_state.flags & HealthState.INPUT_INVALID), flags=128)
    assert not peer.health_state.healthy and peer.health_state.degraded
    peer.until(lambda: peer.diagnostic_has('current_timeout_flags=0x00'))
    assert peer.recover().success
    peer.until(lambda: peer.health_state.flags == 0)
    peer.until(lambda: bool(peer.health_state.flags & HealthState.PROTOCOL_MISMATCH), version=99)
    assert not peer.health_state.healthy
    assert not peer.recover().success
    assert peer.health_state.flags & HealthState.PROTOCOL_MISMATCH


def test_current_fault_recovery_retains_history(peer):
    peer.until(lambda: peer.status.online and not peer.status.degraded)
    peer.until(lambda: peer.diagnostic_has("current_timeout_flags=0x05"), flags=5)
    assert peer.status.online and peer.status.degraded
    assert not peer.recover(flags=5).success
    peer.until(lambda: peer.diagnostic_has("current_timeout_flags=0x00"))
    assert peer.status.degraded
    assert peer.diagnostic_has("history_timeout_flags=0x05")
    response = peer.recover()
    assert response.success, response.message
    peer.until(lambda: peer.status.online and not peer.status.degraded)
    assert peer.diagnostic_has("history_timeout_flags=0x05")
    assert peer.diagnostic_has(" | timeout_flags=0x00")
    assert peer.recover().success
    peer.until(lambda: peer.diagnostic_has("current_timeout_flags=0x02"), flags=2)
    assert peer.status.degraded
    assert peer.diagnostic_has("history_timeout_flags=0x07")


def test_stale_b3_cannot_acknowledge_recovery(peer):
    peer.until(lambda: peer.diagnostic_has("current_timeout_flags=0x01"), flags=1)
    peer.until(lambda: peer.diagnostic_has("current_timeout_flags=0x00"))
    peer.until(lambda: not peer.status.online, flags=None)
    assert not peer.recover(flags=None).success
    assert peer.status.degraded
    peer.until(lambda: peer.status.online)
    assert peer.recover().success


def test_reserved_bits_require_current_clear_before_recovery(peer):
    peer.until(lambda: peer.diagnostic_has("current_timeout_flags=0x80"), flags=0x80)
    assert peer.status.degraded
    assert not peer.recover(flags=0x80).success
    peer.until(lambda: peer.diagnostic_has("current_timeout_flags=0x00"))
    assert peer.status.degraded
    assert peer.recover().success
    peer.until(lambda: not peer.status.degraded)
    assert peer.diagnostic_has("history_timeout_flags=0x80")


def test_legacy_b3_length_rejected_before_v3_recovers(peer):
    peer.until(lambda: peer.diagnostic_has("len_mismatch=") and
               "len_mismatch=0 " not in peer.status.diagnostic,
               version=2, legacy=True)
    assert not peer.status.online
    peer.until(lambda: peer.status.online and not peer.status.degraded)


def test_wrong_version_cannot_be_cleared_by_timeout_reset(peer):
    peer.until(lambda: peer.diagnostic_has("proto_version mismatch"), version=2)
    assert not peer.recover().success
    assert not peer.status.online and peer.status.degraded


def test_reconnect_cannot_clear_pending_recovery_or_history(peer):
    peer.until(lambda: peer.diagnostic_has("current_timeout_flags=0x01"), flags=1)
    os.close(peer.master)
    os.close(peer.slave)
    peer.master = peer.slave = None
    end = time.monotonic() + 0.6
    while time.monotonic() < end:
        rclpy.spin_once(peer.node, timeout_sec=0.02)
    peer.make_pty()
    peer.until(lambda: peer.status.online and
               peer.diagnostic_has("current_timeout_flags=0x00"), timeout=6)
    assert peer.status.degraded
    assert peer.diagnostic_has("history_timeout_flags=0x01")
    assert peer.recover().success
    peer.until(lambda: not peer.status.degraded)


def test_fake_lower_watchdog_current_state_and_channel_independence(monkeypatch):
    now = [10.0]
    monkeypatch.setattr(fake.time, "monotonic", lambda: now[0])
    master, slave = pty.openpty()
    lower = fake.FakeLowerComputer(os.ttyname(slave))
    try:
        lower._apply_timeouts()
        assert lower.timeout_flags == 0  # Not armed before the first valid frame.
        for header, payload in [(0xA1, struct.pack("<fff", 1, 0, 2)),
                                (0xA2, struct.pack("<ffBB", 0, 0, 0, 0)),
                                (0xA3, bytes(2))]:
            lower._handle(header, payload)
        now[0] += 0.2
        lower._apply_timeouts()
        assert lower.timeout_flags == 3
        assert (lower.cmd_vx, lower.cmd_vy, lower.cmd_w) == (0, 0, 0)
        old_count = lower.rx_counts[0xA1]
        lower._handle(0xA1, struct.pack("<fff", float("nan"), 0, 0))
        assert lower.rx_counts[0xA1] == old_count
        assert lower.timeout_flags == 3
        lower._handle(0xA1, struct.pack("<fff", 1, 0, 2))
        assert lower.timeout_flags == 2
        lower._apply_timeouts()
        assert lower.timeout_flags == 2
        assert lower.cmd_vx == 1  # A2/A3 permit does not gate the chassis.
        frame = lower._build(0xB3)
        assert len(frame) == frame[1] == 11
        assert frame[2:4] == bytes([3, 2])
    finally:
        os.close(lower.fd)
        os.close(master)
        os.close(slave)
