#!/usr/bin/env python3
"""Validate and namespace Odin1 ROS messages without changing their semantics.

The external driver owns the device topics and raw TF. This node only provides a
stable SentryNav observation namespace and a fail-closed health report. Message
headers are copied unchanged so measurement time and source frames remain
traceable to the driver.
"""

from collections import deque
from dataclasses import dataclass
from typing import Any, Callable, Optional, Tuple

import math
import rclpy
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Imu, PointCloud2
from sentry_interfaces.msg import SensorHealth


FrameExpectation = Any


def stamp_to_ns(stamp: Any, allow_zero: bool = False) -> Optional[int]:
    """Return a validated ROS stamp, or None for malformed/zero input."""
    try:
        sec = int(stamp.sec)
        nanosec = int(stamp.nanosec)
    except (AttributeError, TypeError, ValueError):
        return None
    if sec < 0 or nanosec < 0 or nanosec >= 1_000_000_000:
        return None
    if not allow_zero and sec == 0 and nanosec == 0:
        return None
    return sec * 1_000_000_000 + nanosec


@dataclass
class StreamState:
    """Track arrival, timestamp, and health state for one Odin stream."""

    name: str
    expected: FrameExpectation
    required: bool
    min_hz: float
    enabled: bool

    def __post_init__(self) -> None:
        """Initialize the bounded arrival histories."""
        self.arrivals = deque()
        self.valid_arrivals = deque()
        self.received_any = False
        self.received_valid = False
        self.last_arrival_ns: Optional[int] = None
        self.last_valid_arrival_ns: Optional[int] = None
        self.last_stamp_ns: Optional[int] = None
        self.last_error = ""
        self.invalid_count = 0
        self.valid_count = 0

    def record_arrival(self, now_ns: int) -> None:
        """Record receipt of any message, including rejected messages."""
        self.received_any = True
        self.last_arrival_ns = now_ns
        self.arrivals.append(now_ns)

    def record_valid(self, now_ns: int) -> None:
        """Record receipt of a message that passed the contract checks."""
        self.last_valid_arrival_ns = now_ns
        self.valid_arrivals.append(now_ns)

    def prune(self, now_ns: int, window_ns: int) -> None:
        """Drop arrival history outside the health measurement window."""
        cutoff = now_ns - window_ns
        while self.arrivals and self.arrivals[0] < cutoff:
            self.arrivals.popleft()
        while self.valid_arrivals and self.valid_arrivals[0] < cutoff:
            self.valid_arrivals.popleft()

    def rate_hz(self, window_s: float) -> float:
        """Return the valid-message rate over the configured window."""
        return float(len(self.valid_arrivals)) / window_s


class Odin1SensorAdapter(Node):
    """Republish Odin streams after checking their source-side contracts."""

    def __init__(self) -> None:
        """Create subscriptions, validated namespace publishers, and health output."""
        super().__init__("odin1_sensor_adapter")

        self.use_sim_time = bool(self.get_parameter("use_sim_time").value)
        self.health_topic = str(
            self.declare_parameter("health_topic", "/sensor/odin/health").value
        )
        self.window_s = float(self.declare_parameter("window_s", 1.0).value)
        self.stream_timeout_s = float(
            self.declare_parameter("stream_timeout_s", 0.5).value
        )
        self.measurement_timeout_s = float(
            self.declare_parameter("measurement_timeout_s", 1.0).value
        )
        self.future_stamp_tolerance_s = float(
            self.declare_parameter("future_stamp_tolerance_s", 0.25).value
        )
        self.health_publish_hz = float(
            self.declare_parameter("health_publish_hz", 10.0).value
        )

        if (
            not math.isfinite(self.window_s)
            or self.window_s <= 0.0
            or not math.isfinite(self.stream_timeout_s)
            or self.stream_timeout_s < 0.0
            or not math.isfinite(self.measurement_timeout_s)
            or self.measurement_timeout_s < 0.0
            or not math.isfinite(self.future_stamp_tolerance_s)
            or self.future_stamp_tolerance_s < 0.0
            or not math.isfinite(self.health_publish_hz)
            or self.health_publish_hz <= 0.0
        ):
            raise ValueError(
                "window/timeout/health parameters must be finite; rates > 0 and "
                "timeouts >= 0"
            )

        self.odom_frame = str(self.declare_parameter("odom_frame", "odin1_odom").value)
        self.imu_frame = str(self.declare_parameter("imu_frame", "odin1_imu").value)
        self.lidar_frame = str(
            self.declare_parameter("lidar_frame", "odin1_lidar").value
        )

        self.input_odom_topic = str(
            self.declare_parameter("input_odom_topic", "/odin1/odometry").value
        )
        self.input_odom_highfreq_topic = str(
            self.declare_parameter(
                "input_odom_highfreq_topic", "/odin1/odometry_highfreq"
            ).value
        )
        self.input_imu_topic = str(
            self.declare_parameter("input_imu_topic", "/odin1/imu").value
        )
        self.input_cloud_topic = str(
            self.declare_parameter("input_cloud_topic", "/odin1/cloud_raw").value
        )
        self.input_cloud_slam_topic = str(
            self.declare_parameter("input_cloud_slam_topic", "/odin1/cloud_slam").value
        )

        self.output_odom_topic = str(
            self.declare_parameter("output_odom_topic", "/sensor/odin/odometry").value
        )
        self.output_odom_highfreq_topic = str(
            self.declare_parameter(
                "output_odom_highfreq_topic", "/sensor/odin/odometry_highfreq"
            ).value
        )
        self.output_imu_topic = str(
            self.declare_parameter("output_imu_topic", "/sensor/odin/imu").value
        )
        self.output_cloud_topic = str(
            self.declare_parameter("output_cloud_topic", "/sensor/odin/cloud").value
        )
        self.output_cloud_slam_topic = str(
            self.declare_parameter(
                "output_cloud_slam_topic", "/sensor/odin/cloud_slam"
            ).value
        )

        self.publish_odom = bool(self.declare_parameter("publish_odom", True).value)
        self.publish_odom_highfreq = bool(
            self.declare_parameter("publish_odom_highfreq", True).value
        )
        self.publish_imu = bool(self.declare_parameter("publish_imu", True).value)
        self.publish_cloud = bool(self.declare_parameter("publish_cloud", True).value)
        self.publish_cloud_slam = bool(
            self.declare_parameter("publish_cloud_slam", True).value
        )

        self.require_odom = bool(self.declare_parameter("require_odom", True).value)
        self.require_odom_highfreq = bool(
            self.declare_parameter("require_odom_highfreq", True).value
        )
        self.require_imu = bool(self.declare_parameter("require_imu", True).value)
        self.require_cloud = bool(self.declare_parameter("require_cloud", True).value)
        self.require_cloud_slam = bool(
            self.declare_parameter("require_cloud_slam", False).value
        )

        self._reliable_qos = QoSProfile(
            depth=10,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
        )
        self._health_pub = self.create_publisher(
            SensorHealth, self.health_topic, self._reliable_qos
        )

        self._states = {}
        self._subscriptions = []
        self._publishers = []

        self._odom_state, self._odom_pub = self._add_stream(
            "odometry",
            self.input_odom_topic,
            self.output_odom_topic,
            Odometry,
            (self.odom_frame, self.imu_frame),
            self.publish_odom,
            self.require_odom,
            float(self.declare_parameter("min_odom_hz", 5.0).value),
            lambda msg: self._odom_callback(msg),
        )
        self._odom_highfreq_state, self._odom_highfreq_pub = self._add_stream(
            "odometry_highfreq",
            self.input_odom_highfreq_topic,
            self.output_odom_highfreq_topic,
            Odometry,
            (self.odom_frame, self.imu_frame),
            self.publish_odom_highfreq,
            self.require_odom_highfreq,
            float(self.declare_parameter("min_odom_highfreq_hz", 100.0).value),
            lambda msg: self._odom_highfreq_callback(msg),
        )
        self._imu_state, self._imu_pub = self._add_stream(
            "imu",
            self.input_imu_topic,
            self.output_imu_topic,
            Imu,
            self.imu_frame,
            self.publish_imu,
            self.require_imu,
            float(self.declare_parameter("min_imu_hz", 100.0).value),
            lambda msg: self._imu_callback(msg),
        )
        self._cloud_state, self._cloud_pub = self._add_stream(
            "cloud_raw",
            self.input_cloud_topic,
            self.output_cloud_topic,
            PointCloud2,
            self.lidar_frame,
            self.publish_cloud,
            self.require_cloud,
            float(self.declare_parameter("min_cloud_hz", 5.0).value),
            lambda msg: self._cloud_callback(msg),
        )
        self._cloud_slam_state, self._cloud_slam_pub = self._add_stream(
            "cloud_slam",
            self.input_cloud_slam_topic,
            self.output_cloud_slam_topic,
            PointCloud2,
            self.odom_frame,
            self.publish_cloud_slam,
            self.require_cloud_slam,
            float(self.declare_parameter("min_cloud_slam_hz", 5.0).value),
            lambda msg: self._cloud_slam_callback(msg),
        )

        period_ns = int(1_000_000_000.0 / self.health_publish_hz)
        self._health_timer = self.create_timer(
            period_ns / 1_000_000_000.0, self._health_tick
        )
        self.get_logger().info(
            "Odin1 adapter started: raw topics preserved, outputs under /sensor/odin"
        )

    def _add_stream(
        self,
        name: str,
        input_topic: str,
        output_topic: str,
        msg_type: Any,
        expected: FrameExpectation,
        publish: bool,
        required: bool,
        min_hz: float,
        callback: Callable[[Any], None],
    ) -> Tuple[StreamState, Optional[Any]]:
        state = StreamState(name, expected, required, min_hz, publish)
        if not math.isfinite(min_hz) or min_hz < 0.0:
            raise ValueError(f"{name} minimum rate must be finite and >= 0")
        self._states[name] = state
        if not publish:
            return state, None
        publisher = self.create_publisher(msg_type, output_topic, self._reliable_qos)
        self._publishers.append(publisher)
        self._subscriptions.append(
            self.create_subscription(
                msg_type, input_topic, callback, self._reliable_qos
            )
        )
        return state, publisher

    def _accept(self, state: StreamState, msg: Any, publisher: Any) -> None:
        now_ns = int(self.get_clock().now().nanoseconds)
        state.record_arrival(now_ns)

        stamp_ns = stamp_to_ns(msg.header.stamp)
        if stamp_ns is None:
            state.invalid_count += 1
            state.last_error = "invalid or zero header stamp"
            return

        expected = state.expected
        if isinstance(expected, tuple):
            actual = (str(msg.header.frame_id), str(msg.child_frame_id))
        else:
            actual = str(msg.header.frame_id)
        if actual != expected:
            state.invalid_count += 1
            state.last_error = f"unexpected frame {actual!r}, expected {expected!r}"
            return

        if state.last_stamp_ns is not None and stamp_ns <= state.last_stamp_ns:
            relation = "duplicate" if stamp_ns == state.last_stamp_ns else "backward"
            state.invalid_count += 1
            state.last_error = f"{relation} measurement timestamp"
            return

        now_stamp_delta_s = (now_ns - stamp_ns) * 1e-9
        if now_ns > 0 and now_stamp_delta_s > self.measurement_timeout_s:
            state.invalid_count += 1
            state.last_error = f"measurement too old ({now_stamp_delta_s:.3f}s)"
            return
        if now_ns > 0 and now_stamp_delta_s < -self.future_stamp_tolerance_s:
            state.invalid_count += 1
            state.last_error = (
                f"measurement is in the future ({-now_stamp_delta_s:.3f}s)"
            )
            return

        state.last_stamp_ns = stamp_ns
        state.received_valid = True
        state.valid_count += 1
        state.last_error = ""
        state.record_valid(now_ns)
        # This is a direct message copy. In particular, header.stamp is not replaced
        # with node time; the adapter is a namespace/contract boundary only.
        publisher.publish(msg)

    def _odom_callback(self, msg: Odometry) -> None:
        self._accept(self._odom_state, msg, self._odom_pub)

    def _odom_highfreq_callback(self, msg: Odometry) -> None:
        self._accept(self._odom_highfreq_state, msg, self._odom_highfreq_pub)

    def _imu_callback(self, msg: Imu) -> None:
        self._accept(self._imu_state, msg, self._imu_pub)

    def _cloud_callback(self, msg: PointCloud2) -> None:
        self._accept(self._cloud_state, msg, self._cloud_pub)

    def _cloud_slam_callback(self, msg: PointCloud2) -> None:
        self._accept(self._cloud_slam_state, msg, self._cloud_slam_pub)

    def _state_diagnostic(self, state: StreamState, now_ns: int) -> Tuple[bool, str]:
        if not state.enabled:
            return state.required, "disabled"
        if state.last_error:
            return True, state.last_error
        if not state.received_valid:
            return True, "no valid message yet"
        assert state.last_valid_arrival_ns is not None
        age_s = (now_ns - state.last_valid_arrival_ns) * 1e-9
        rate = state.rate_hz(self.window_s)
        if age_s < 0.0:
            return True, "clock moved backwards for arrival age"
        if age_s > self.stream_timeout_s:
            return True, f"stale ({age_s:.3f}s)"
        if rate < state.min_hz:
            return True, f"rate {rate:.1f}Hz below {state.min_hz:.1f}Hz"
        return False, f"ok {rate:.1f}Hz age={age_s:.3f}s"

    def _health_tick(self) -> None:
        now_ns = int(self.get_clock().now().nanoseconds)
        faults = []
        warnings = []
        summaries = []
        window_ns = int(self.window_s * 1_000_000_000.0)
        for state in self._states.values():
            state.prune(now_ns, window_ns)
            fault, diagnostic = self._state_diagnostic(state, now_ns)
            summaries.append(f"{state.name}:{diagnostic}")
            if fault and state.required:
                faults.append(f"{state.name}:{diagnostic}")
            elif fault and state.enabled:
                warnings.append(f"optional {state.name}:{diagnostic}")

        health = SensorHealth()
        health.header.stamp = self.get_clock().now().to_msg()
        health.sensor_name = "odin1"
        health.healthy = not faults
        health.degraded = bool(faults)
        diagnostic = "; ".join(faults + warnings)
        if not diagnostic:
            diagnostic = "streams ok"
        health.diagnostic = diagnostic + " | " + ", ".join(summaries)
        self._health_pub.publish(health)


def main(args: Optional[list] = None) -> None:
    """Run the adapter until ROS requests shutdown."""
    rclpy.init(args=args)
    node = Odin1SensorAdapter()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    except ExternalShutdownException:
        pass
    finally:
        try:
            node.destroy_node()
        except KeyboardInterrupt:
            pass
        except Exception:
            pass
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
