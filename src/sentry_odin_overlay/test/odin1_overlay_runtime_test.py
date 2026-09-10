"""Synthetic message and TF regressions for the Odin opt-in boundary."""

import importlib.util
import sys
from pathlib import Path
from types import SimpleNamespace

from nav_msgs.msg import Odometry
from tf2_msgs.msg import TFMessage
from geometry_msgs.msg import TransformStamped


PKG = Path(__file__).parents[1]


def _load_script(name: str):
    path = PKG / "scripts" / name
    spec = importlib.util.spec_from_file_location(name.replace(".", "_"), path)
    module = importlib.util.module_from_spec(spec)
    assert spec.loader is not None
    sys.modules[spec.name] = module
    spec.loader.exec_module(module)
    return module


class _Clock:
    def __init__(self, now_ns: int):
        self._now_ns = now_ns

    def now(self):
        return SimpleNamespace(nanoseconds=self._now_ns)


class _Publisher:
    def __init__(self):
        self.messages = []

    def publish(self, message):
        self.messages.append(message)


def _odom(stamp_ns: int, parent="odin1_odom", child="odin1_imu"):
    message = Odometry()
    message.header.stamp.sec = stamp_ns // 1_000_000_000
    message.header.stamp.nanosec = stamp_ns % 1_000_000_000
    message.header.frame_id = parent
    message.child_frame_id = child
    message.pose.pose.position.x = 1.25
    return message


def _tf(stamp_ns: int, parent="odin1_odom", child="odin1_imu"):
    message = TransformStamped()
    message.header.stamp.sec = stamp_ns // 1_000_000_000
    message.header.stamp.nanosec = stamp_ns % 1_000_000_000
    message.header.frame_id = parent
    message.child_frame_id = child
    message.transform.rotation.w = 1.0
    return message


def test_sensor_adapter_preserves_valid_message_and_rejects_bad_followup():
    module = _load_script("odin1_sensor_adapter.py")
    state = module.StreamState("odometry", ("odin1_odom", "odin1_imu"), True, 0.0, True)
    publisher = _Publisher()
    adapter = module.Odin1SensorAdapter.__new__(module.Odin1SensorAdapter)
    adapter.measurement_timeout_s = 1.0
    adapter.future_stamp_tolerance_s = 0.25
    adapter.get_clock = lambda: _Clock(10_100_000_000)

    valid = _odom(10_000_000_000)
    adapter._accept(state, valid, publisher)
    assert publisher.messages == [valid]
    assert publisher.messages[0].header.stamp == valid.header.stamp
    assert state.received_valid
    assert state.last_error == ""

    wrong_frame = _odom(10_200_000_000, child="wrong_imu")
    adapter._accept(state, wrong_frame, publisher)
    assert publisher.messages == [valid]
    fault, diagnostic = adapter._state_diagnostic(state, 10_200_000_000)
    assert fault
    assert "unexpected frame" in diagnostic

    duplicate = _odom(10_000_000_000)
    adapter._accept(state, duplicate, publisher)
    assert publisher.messages == [valid]
    assert "duplicate" in state.last_error


def test_sensor_adapter_rejects_old_and_future_measurements():
    module = _load_script("odin1_sensor_adapter.py")
    adapter = module.Odin1SensorAdapter.__new__(module.Odin1SensorAdapter)
    adapter.measurement_timeout_s = 0.5
    adapter.future_stamp_tolerance_s = 0.1
    adapter.get_clock = lambda: _Clock(20_000_000_000)
    publisher = _Publisher()

    old_state = module.StreamState("old", "odin1_imu", True, 0.0, True)
    adapter._accept(
        old_state,
        _odom(19_000_000_000, parent="odin1_imu", child="odin1_imu"),
        publisher,
    )
    assert "too old" in old_state.last_error

    future_state = module.StreamState("future", "odin1_imu", True, 0.0, True)
    adapter._accept(
        future_state,
        _odom(20_200_000_000, parent="odin1_imu", child="odin1_imu"),
        publisher,
    )
    assert "future" in future_state.last_error
    assert not publisher.messages


def test_sensor_adapter_marks_required_disabled_stream_as_fault():
    module = _load_script("odin1_sensor_adapter.py")
    adapter = module.Odin1SensorAdapter.__new__(module.Odin1SensorAdapter)
    state = module.StreamState("disabled", "odin1_imu", True, 0.0, False)

    assert adapter._state_diagnostic(state, 1_000_000_000) == (True, "disabled")


def test_tf_monitor_tracks_raw_direction_and_timestamp_faults():
    module = _load_script("odin1_tf_monitor.py")
    monitor = module.Odin1TfMonitor.__new__(module.Odin1TfMonitor)
    monitor.measurement_timeout_s = 1.0
    monitor.future_stamp_tolerance_s = 0.25
    monitor.timeout_s = 0.5
    monitor.get_clock = lambda: _Clock(30_100_000_000)
    edge = module.EdgeState("odom_to_imu", "odin1_odom", "odin1_imu", True)
    monitor.edges = {"odom_to_imu": edge}
    monitor._edge_by_pair = {(edge.parent, edge.child): edge}
    monitor._reverse_edge_by_pair = {(edge.child, edge.parent): edge}
    monitor._unexpected_reverse_count = 0

    monitor._consume(TFMessage(transforms=[_tf(30_000_000_000)]), False)
    assert edge.count == 1
    assert monitor._edge_state(edge, 30_100_000_000).startswith("ok")

    monitor._consume(TFMessage(transforms=[_tf(30_000_000_000)]), False)
    assert (
        monitor._edge_state(edge, 30_100_000_000)
        == "duplicate TF measurement timestamp"
    )

    monitor._consume(
        TFMessage(
            transforms=[
                _tf(30_200_000_000),
                _tf(30_200_000_000, "odin1_imu", "odin1_odom"),
            ]
        ),
        False,
    )
    assert "unexpected reverse TF" in monitor._edge_state(edge, 30_100_000_000)


def test_tf_monitor_accepts_static_edge_without_expiring_it():
    module = _load_script("odin1_tf_monitor.py")
    monitor = module.Odin1TfMonitor.__new__(module.Odin1TfMonitor)
    monitor.measurement_timeout_s = 1.0
    monitor.future_stamp_tolerance_s = 0.25
    monitor.timeout_s = 0.5
    monitor.get_clock = lambda: _Clock(40_000_000_000)
    edge = module.EdgeState("imu_to_lidar", "odin1_imu", "odin1_lidar", True)
    monitor.edges = {"imu_to_lidar": edge}
    monitor._edge_by_pair = {(edge.parent, edge.child): edge}
    monitor._reverse_edge_by_pair = {(edge.child, edge.parent): edge}
    monitor._unexpected_reverse_count = 0

    monitor._consume(TFMessage(transforms=[_tf(0, "odin1_imu", "odin1_lidar")]), True)
    assert monitor._edge_state(edge, 45_000_000_000) == "ok static"
