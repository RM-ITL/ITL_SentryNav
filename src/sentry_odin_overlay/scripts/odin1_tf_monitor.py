#!/usr/bin/env python3
"""Observe Odin1 raw TF edges without publishing a replacement tree."""

from dataclasses import dataclass
from typing import Any, Dict, Optional

import math
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sentry_interfaces.msg import SensorHealth, TfContractStatus
from tf2_msgs.msg import TFMessage


def stamp_to_ns(stamp: Any, allow_zero: bool = False) -> Optional[int]:
    """Return a validated ROS timestamp in nanoseconds, or None."""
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
class EdgeState:
    """Track one expected parent-to-child TF edge."""

    name: str
    parent: str
    child: str
    required: bool

    def __post_init__(self) -> None:
        """Initialize edge counters and timestamp state."""
        self.count = 0
        self.last_arrival_ns: Optional[int] = None
        self.last_valid_arrival_ns: Optional[int] = None
        self.last_stamp_ns: Optional[int] = None
        self.invalid_count = 0
        self.reverse_count = 0
        self.last_error = ""
        self.last_is_static = False


class Odin1TfMonitor(Node):
    """Report the external driver's raw TF contract without publishing TF."""

    def __init__(self) -> None:
        """Create read-only subscriptions and structured health publishers."""
        super().__init__("odin1_tf_monitor")
        self.health_topic = str(
            self.declare_parameter("health_topic", "/sensor/odin/tf_health").value
        )
        self.status_topic = str(
            self.declare_parameter("status_topic", "/sensor/odin/tf_status").value
        )
        self.odom_frame = str(self.declare_parameter("odom_frame", "odin1_odom").value)
        self.imu_frame = str(self.declare_parameter("imu_frame", "odin1_imu").value)
        self.lidar_frame = str(
            self.declare_parameter("lidar_frame", "odin1_lidar").value
        )
        self.camera_frame = str(
            self.declare_parameter("camera_frame", "odin1_camera").value
        )
        self.map_frame = str(self.declare_parameter("map_frame", "odin1_map").value)
        self.timeout_s = float(self.declare_parameter("tf_timeout_s", 0.5).value)
        self.measurement_timeout_s = float(
            self.declare_parameter("measurement_timeout_s", 1.0).value
        )
        self.future_stamp_tolerance_s = float(
            self.declare_parameter("future_stamp_tolerance_s", 0.25).value
        )
        self.require_odom_imu = bool(
            self.declare_parameter("require_odom_imu", True).value
        )
        self.require_imu_lidar = bool(
            self.declare_parameter("require_imu_lidar", True).value
        )
        self.require_odom_camera = bool(
            self.declare_parameter("require_odom_camera", False).value
        )
        self.require_relocalization_tf = bool(
            self.declare_parameter("require_relocalization_tf", False).value
        )
        self.publish_rate_hz = float(
            self.declare_parameter("publish_rate_hz", 10.0).value
        )
        if (
            not math.isfinite(self.timeout_s)
            or self.timeout_s < 0.0
            or not math.isfinite(self.measurement_timeout_s)
            or self.measurement_timeout_s < 0.0
            or not math.isfinite(self.future_stamp_tolerance_s)
            or self.future_stamp_tolerance_s < 0.0
            or not math.isfinite(self.publish_rate_hz)
            or self.publish_rate_hz <= 0.0
        ):
            raise ValueError(
                "TF timeout/rate parameters must be finite; rate > 0 and timeouts >= 0"
            )

        self.edges: Dict[str, EdgeState] = {
            "odom_to_imu": EdgeState(
                "odom_to_imu", self.odom_frame, self.imu_frame, self.require_odom_imu
            ),
            "imu_to_lidar": EdgeState(
                "imu_to_lidar", self.imu_frame, self.lidar_frame, self.require_imu_lidar
            ),
            "odom_to_camera": EdgeState(
                "odom_to_camera",
                self.odom_frame,
                self.camera_frame,
                self.require_odom_camera,
            ),
            "odom_to_map": EdgeState(
                "odom_to_map",
                self.odom_frame,
                self.map_frame,
                self.require_relocalization_tf,
            ),
        }
        self._edge_by_pair = {
            (edge.parent, edge.child): edge for edge in self.edges.values()
        }
        self._reverse_edge_by_pair = {
            (edge.child, edge.parent): edge for edge in self.edges.values()
        }
        self._unexpected_reverse_count = 0

        reliable = QoSProfile(
            depth=10,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
        )
        self.health_pub = self.create_publisher(
            SensorHealth, self.health_topic, reliable
        )
        self.status_pub = self.create_publisher(
            TfContractStatus, self.status_topic, reliable
        )

        dynamic_qos = QoSProfile(
            depth=100,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
        )
        static_qos = QoSProfile(
            depth=100,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.tf_sub = self.create_subscription(
            TFMessage, "/tf", self._on_dynamic_tf, dynamic_qos
        )
        self.tf_static_sub = self.create_subscription(
            TFMessage, "/tf_static", self._on_static_tf, static_qos
        )
        self.timer = self.create_timer(1.0 / self.publish_rate_hz, self._publish_health)
        self.get_logger().info(
            "Odin1 TF monitor started; raw odin1_* edges are observed, never inverted"
        )

    def _consume(self, message: TFMessage, is_static: bool) -> None:
        now_ns = int(self.get_clock().now().nanoseconds)
        seen = set()
        reverse_edges = []
        for transform in message.transforms:
            pair = (str(transform.header.frame_id), str(transform.child_frame_id))
            edge = self._edge_by_pair.get(pair)
            if edge is None:
                reverse_edge = self._reverse_edge_by_pair.get(pair)
                if reverse_edge is not None:
                    self._unexpected_reverse_count += 1
                    reverse_edge.reverse_count += 1
                    reverse_edges.append(reverse_edge)
                continue
            if pair in seen:
                edge.last_error = "duplicate TF edge in one TFMessage"
                continue
            seen.add(pair)
            stamp_ns = stamp_to_ns(transform.header.stamp, allow_zero=is_static)
            if stamp_ns is None:
                edge.invalid_count += 1
                edge.last_error = "invalid or zero TF stamp"
                continue
            if not is_static and edge.last_stamp_ns is not None:
                if stamp_ns == edge.last_stamp_ns:
                    edge.last_error = "duplicate TF measurement timestamp"
                    continue
                if stamp_ns < edge.last_stamp_ns:
                    edge.last_error = "backward TF measurement timestamp"
                    continue
            if not is_static and now_ns > 0:
                age_s = (now_ns - stamp_ns) * 1e-9
                if age_s > self.measurement_timeout_s:
                    edge.last_error = f"TF measurement too old ({age_s:.3f}s)"
                    continue
                if age_s < -self.future_stamp_tolerance_s:
                    edge.last_error = f"TF measurement is in the future ({-age_s:.3f}s)"
                    continue
            edge.count += 1
            edge.last_arrival_ns = now_ns
            edge.last_valid_arrival_ns = now_ns
            edge.last_stamp_ns = stamp_ns
            edge.last_is_static = is_static
            edge.last_error = ""

        for edge in reverse_edges:
            edge.last_error = f"unexpected reverse TF {edge.child}->{edge.parent}"

    def _on_dynamic_tf(self, message: TFMessage) -> None:
        self._consume(message, False)

    def _on_static_tf(self, message: TFMessage) -> None:
        self._consume(message, True)

    def _edge_state(self, edge: EdgeState, now_ns: int) -> str:
        if edge.count == 0:
            return edge.last_error if edge.last_error else "missing"
        if edge.last_error:
            return edge.last_error
        if edge.last_is_static:
            return "ok static"
        assert edge.last_valid_arrival_ns is not None
        age_s = (now_ns - edge.last_valid_arrival_ns) * 1e-9
        if age_s < 0.0:
            return "arrival clock moved backwards"
        if age_s > self.timeout_s:
            return f"stale ({age_s:.3f}s)"
        return f"ok age={age_s:.3f}s"

    def _publish_health(self) -> None:
        now_ns = int(self.get_clock().now().nanoseconds)
        faults = []
        summaries = []
        missing = False
        duplicate = False
        stale = False
        for edge in self.edges.values():
            state = self._edge_state(edge, now_ns)
            summaries.append(f"{edge.parent}->{edge.child}:{state}")
            if edge.required or state.startswith("unexpected reverse"):
                faults.append(f"{edge.name}:{state}")
            if not edge.required and state != "missing" and not state.startswith("ok"):
                summaries.append(f"optional {edge.name}:{state}")
            missing = missing or edge.required and state == "missing"
            duplicate = duplicate or edge.required and "duplicate" in state
            stale = (
                stale
                or edge.required
                and any(
                    token in state
                    for token in (
                        "stale",
                        "backward",
                        "future",
                        "too old",
                        "clock moved",
                    )
                )
            )

        healthy = not faults
        health = SensorHealth()
        health.header.stamp = self.get_clock().now().to_msg()
        health.sensor_name = "odin1_tf"
        health.healthy = healthy
        health.degraded = not healthy
        health.diagnostic = "; ".join(faults) if faults else "raw TF edges ok"
        health.diagnostic += " | " + ", ".join(summaries)
        self.health_pub.publish(health)

        primary = self.edges["odom_to_imu"]
        status = TfContractStatus()
        status.header.stamp = health.header.stamp
        status.source_frame = primary.parent
        status.target_frame = primary.child
        status.healthy = healthy
        status.missing = missing
        status.duplicate = duplicate
        status.stale = stale
        status.diagnostic = health.diagnostic
        self.status_pub.publish(status)


def main(args=None) -> None:
    """Run the read-only TF monitor until ROS requests shutdown."""
    rclpy.init(args=args)
    node = Odin1TfMonitor()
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
