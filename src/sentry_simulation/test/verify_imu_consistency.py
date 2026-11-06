#!/usr/bin/env python3
# pyright: reportMissingImports=false, reportAttributeAccessIssue=false

"""用 IMU link 后求解运动反算比力，检查 Gazebo IMU 的物理一致性。

该判据不读取 Point-LIO。真值插件只发布 mid360_imu link 的世界位姿和局部速度；
本脚本对相邻速度做差分、减去重力并旋回 IMU 系，再与 /sensor/mid360/imu 对时比较。

当前 VelocityControl profile 预期在自转/顶墙工况 FAIL：它在每个物理步先运动学赋速，
接触约束再把速度拉回，IMU 会看到后求解轨迹中不存在的伪加速度。限幅力控
profile 应在同一判据下 PASS。
"""

import bisect
import json
import math
import statistics
import sys
import time
from dataclasses import dataclass
from pathlib import Path

import rclpy
from sentry_simulation.command_rate import CommandRate
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu
from sentry_simulation.ground_truth_guard import GroundTruthGuard
from sentry_simulation.imu_consistency import specific_force_from_link_samples
from std_msgs.msg import Float64

OBSTACLE_X = 0.0
OBSTACLE_Y = 2.0
DRIVE_SPEED_MPS = 0.5
SPIN_SPEED_RADPS = 0.8

MIN_PAIRED_SAMPLES = 120
MAX_MATCH_DT_S = 0.0005
MIN_TRUTH_DT_S = 0.0005
MAX_TRUTH_DT_S = 0.002

# 仿真无传感器噪声；门限主要给 bridge 调度和有限差分留余量。
MAX_ACC_MEDIAN_ERROR_MPS2 = 0.75
MAX_ACC_P95_ERROR_MPS2 = 3.0
MAX_GYRO_MEDIAN_ERROR_RADPS = 0.02
MAX_GYRO_P95_ERROR_RADPS = 0.10


@dataclass(frozen=True)
class ImuSample:
    stamp_ns: int
    acceleration: tuple[float, float, float]
    angular_velocity: tuple[float, float, float]


@dataclass(frozen=True)
class TruthSample:
    stamp_ns: int
    orientation: tuple[float, float, float, float]
    linear_velocity_link: tuple[float, float, float]
    angular_velocity_link: tuple[float, float, float]


@dataclass(frozen=True)
class PhaseWindow:
    name: str
    start_ns: int
    end_ns: int


def _stamp_ns(message) -> int:
    return message.header.stamp.sec * 1_000_000_000 + message.header.stamp.nanosec


def _yaw(quaternion) -> float:
    return math.atan2(
        2.0 * (quaternion.w * quaternion.z + quaternion.x * quaternion.y),
        1.0 - 2.0 * (quaternion.y * quaternion.y + quaternion.z * quaternion.z),
    )


def _norm(vector) -> float:
    return math.sqrt(sum(value * value for value in vector))


def _percentile(values: list[float], fraction: float) -> float:
    ordered = sorted(values)
    return ordered[round(fraction * (len(ordered) - 1))]


class ImuConsistencyVerifier(Node):
    def __init__(self) -> None:
        super().__init__("verify_imu_consistency")
        self.imu_samples: list[ImuSample] = []
        self.truth_samples: list[TruthSample] = []
        self.gt_last = None
        self.gt_guard = GroundTruthGuard(self)

        self.create_subscription(
            Imu, "/sensor/mid360/imu", self._on_imu, qos_profile_sensor_data
        )
        self.create_subscription(
            Odometry, "/sim/imu_link_gt", self._on_truth, qos_profile_sensor_data
        )
        self.create_subscription(
            Odometry, "/sim/odometry_gt", self._on_gt, qos_profile_sensor_data
        )
        self.cmd_pub = self.create_publisher(Twist, "/cmd_vel_sim", 10)
        self.gimbal_pub = self.create_publisher(Float64, "/sim/gimbal_yaw_cmd", 10)

    def _on_imu(self, message: Imu) -> None:
        acceleration = message.linear_acceleration
        angular = message.angular_velocity
        self.imu_samples.append(
            ImuSample(
                _stamp_ns(message),
                (acceleration.x, acceleration.y, acceleration.z),
                (angular.x, angular.y, angular.z),
            )
        )

    def _on_truth(self, message: Odometry) -> None:
        orientation = message.pose.pose.orientation
        linear = message.twist.twist.linear
        angular = message.twist.twist.angular
        self.truth_samples.append(
            TruthSample(
                _stamp_ns(message),
                (orientation.x, orientation.y, orientation.z, orientation.w),
                (linear.x, linear.y, linear.z),
                (angular.x, angular.y, angular.z),
            )
        )

    def _on_gt(self, message: Odometry) -> None:
        self.gt_guard.observe(message)
        position = message.pose.pose.position
        self.gt_last = (
            position.x,
            position.y,
            _yaw(message.pose.pose.orientation),
        )

    def send_command(self, vx: float, vy: float, wz: float = 0.0) -> None:
        message = Twist()
        message.linear.x = vx
        message.linear.y = vy
        message.angular.z = wz
        self.cmd_pub.publish(message)

    def send_gimbal(self, angle: float) -> None:
        message = Float64()
        message.data = angle
        self.gimbal_pub.publish(message)

    def spin_for(self, duration_s: float, driver=None) -> None:
        if not hasattr(self, "command_rate"):
            self.command_rate = CommandRate(100.0)
        start = time.monotonic()
        deadline = start + duration_s
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.01)
            if driver is not None and self.command_rate.due(time.monotonic()):
                driver(time.monotonic() - start)

    def wait_ready(self, timeout_s: float = 30.0) -> bool:
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.05)
            if (
                len(self.imu_samples) >= 20
                and len(self.truth_samples) >= 20
                and self.gt_last is not None
            ):
                return True
        return False

    def run_phase(
        self,
        name: str,
        duration_s: float,
        driver,
        trim_start_s: float = 0.3,
        trim_end_s: float = 0.3,
    ) -> PhaseWindow:
        self.spin_for(0.05, driver)
        start_ns = self.get_clock().now().nanoseconds
        self.spin_for(duration_s, driver)
        end_ns = self.get_clock().now().nanoseconds
        window = PhaseWindow(
            name,
            start_ns + int(trim_start_s * 1e9),
            end_ns - int(trim_end_s * 1e9),
        )
        if window.end_ns <= window.start_ns:
            raise RuntimeError(f"{name} 阶段裁剪后没有有效时间窗")
        return window

    def drive_toward_obstacle(self, _elapsed_s: float = 0.0) -> None:
        if self.gt_last is None:
            return
        x, y, yaw = self.gt_last
        dx = OBSTACLE_X - x
        dy = OBSTACLE_Y - y
        distance = math.hypot(dx, dy)
        if distance < 1e-9:
            return
        dx /= distance
        dy /= distance
        cosine = math.cos(-yaw)
        sine = math.sin(-yaw)
        self.send_command(
            DRIVE_SPEED_MPS * (dx * cosine - dy * sine),
            DRIVE_SPEED_MPS * (dx * sine + dy * cosine),
        )

    def distance_to_obstacle(self) -> float:
        if self.gt_last is None:
            return float("inf")
        return math.hypot(self.gt_last[0] - OBSTACLE_X, self.gt_last[1] - OBSTACLE_Y)

    def approach_obstacle(self, timeout_s: float = 20.0) -> bool:
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline and rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.01)
            self.drive_toward_obstacle()
            if self.distance_to_obstacle() < 0.50:
                return True
        return False

    def stop(self, duration_s: float = 1.0) -> None:
        self.spin_for(
            duration_s,
            lambda _elapsed: (self.send_command(0.0, 0.0), self.send_gimbal(0.0)),
        )


def _phase_metrics(
    imu_samples: list[ImuSample],
    truth_samples: list[TruthSample],
    window: PhaseWindow,
) -> dict:
    imu = sorted(
        (sample for sample in imu_samples if window.start_ns <= sample.stamp_ns <= window.end_ns),
        key=lambda sample: sample.stamp_ns,
    )
    truth = sorted(
        (
            sample
            for sample in truth_samples
            if window.start_ns <= sample.stamp_ns <= window.end_ns
        ),
        key=lambda sample: sample.stamp_ns,
    )
    acceleration_errors: list[float] = []
    gyro_errors: list[float] = []
    actual_norms: list[float] = []
    expected_norms: list[float] = []
    match_offsets_s: list[float] = []

    truth_stamps = [sample.stamp_ns for sample in truth]
    for actual in imu:
        index = bisect.bisect_left(truth_stamps, actual.stamp_ns)
        choices = [
            candidate for candidate in (index - 1, index) if 0 <= candidate < len(truth)
        ]
        if not choices:
            continue
        current_index = min(
            choices,
            key=lambda candidate: abs(truth[candidate].stamp_ns - actual.stamp_ns),
        )
        if current_index == 0:
            continue
        current = truth[current_index]
        previous = truth[current_index - 1]
        offset_s = abs(actual.stamp_ns - current.stamp_ns) * 1e-9
        if offset_s > MAX_MATCH_DT_S:
            continue
        dt_s = (current.stamp_ns - previous.stamp_ns) * 1e-9
        if not MIN_TRUTH_DT_S <= dt_s <= MAX_TRUTH_DT_S:
            continue

        try:
            expected = specific_force_from_link_samples(
                previous.stamp_ns * 1e-9,
                previous.orientation,
                previous.linear_velocity_link,
                current.stamp_ns * 1e-9,
                current.orientation,
                current.linear_velocity_link,
            )
        except ValueError:
            continue

        if not all(
            math.isfinite(value)
            for value in (*actual.acceleration, *actual.angular_velocity, *expected)
        ):
            continue
        acceleration_errors.append(
            _norm(tuple(actual.acceleration[i] - expected[i] for i in range(3)))
        )
        gyro_errors.append(
            _norm(
                tuple(
                    actual.angular_velocity[i] - current.angular_velocity_link[i]
                    for i in range(3)
                )
            )
        )
        actual_norms.append(_norm(actual.acceleration))
        expected_norms.append(_norm(expected))
        match_offsets_s.append(offset_s)

    metrics = {
        "phase": window.name,
        "imu_samples": len(imu),
        "truth_samples": len(truth),
        "paired_samples": len(acceleration_errors),
    }
    if not acceleration_errors:
        return metrics
    metrics.update(
        {
            "acc_error_median_mps2": statistics.median(acceleration_errors),
            "acc_error_p95_mps2": _percentile(acceleration_errors, 0.95),
            "acc_error_max_mps2": max(acceleration_errors),
            "gyro_error_median_radps": statistics.median(gyro_errors),
            "gyro_error_p95_radps": _percentile(gyro_errors, 0.95),
            "actual_acc_norm_median_mps2": statistics.median(actual_norms),
            "expected_acc_norm_median_mps2": statistics.median(expected_norms),
            "match_offset_max_s": max(match_offsets_s),
        }
    )
    return metrics


def _metric_failures(metrics: dict) -> list[str]:
    phase = metrics["phase"]
    failures = []
    if metrics["paired_samples"] < MIN_PAIRED_SAMPLES:
        return [
            f"{phase}: 配对样本 {metrics['paired_samples']} < {MIN_PAIRED_SAMPLES}"
        ]
    if metrics["acc_error_median_mps2"] > MAX_ACC_MEDIAN_ERROR_MPS2:
        failures.append(
            f"{phase}: 加速度误差中位 {metrics['acc_error_median_mps2']:.3f} > "
            f"{MAX_ACC_MEDIAN_ERROR_MPS2:.3f} m/s²"
        )
    if metrics["acc_error_p95_mps2"] > MAX_ACC_P95_ERROR_MPS2:
        failures.append(
            f"{phase}: 加速度误差 P95 {metrics['acc_error_p95_mps2']:.3f} > "
            f"{MAX_ACC_P95_ERROR_MPS2:.3f} m/s²"
        )
    if metrics["gyro_error_median_radps"] > MAX_GYRO_MEDIAN_ERROR_RADPS:
        failures.append(
            f"{phase}: 角速度误差中位 {metrics['gyro_error_median_radps']:.4f} > "
            f"{MAX_GYRO_MEDIAN_ERROR_RADPS:.4f} rad/s"
        )
    if metrics["gyro_error_p95_radps"] > MAX_GYRO_P95_ERROR_RADPS:
        failures.append(
            f"{phase}: 角速度误差 P95 {metrics['gyro_error_p95_radps']:.4f} > "
            f"{MAX_GYRO_P95_ERROR_RADPS:.4f} rad/s"
        )
    return failures


def main() -> int:
    rclpy.init()
    node = ImuConsistencyVerifier()
    profile_name = str(node.declare_parameter("profile_name", "velocity").value)
    output_path = str(node.declare_parameter("output_path", "").value)
    windows: list[PhaseWindow] = []
    failures: list[str] = []

    try:
        print(f"IMU 一致性判据：profile={profile_name}", flush=True)
        if not node.wait_ready():
            print("FAIL: 收不到 /sensor/mid360/imu、/sim/imu_link_gt 或 /sim/odometry_gt")
            return 2

        print("[settle] 归零并等待 1.5 s", flush=True)
        node.stop(1.5)

        print("[static] 静止 2.5 s", flush=True)
        windows.append(
            node.run_phase("static", 2.5, lambda _elapsed: node.send_command(0.0, 0.0))
        )

        print("[gimbal] 云台 ±0.45 rad @ 0.6 Hz 连续摆动 4.0 s", flush=True)
        windows.append(
            node.run_phase(
                "gimbal",
                4.0,
                lambda elapsed: (
                    node.send_command(0.0, 0.0),
                    node.send_gimbal(0.45 * math.sin(2.0 * math.pi * 0.6 * elapsed)),
                ),
                trim_start_s=0.4,
                trim_end_s=0.4,
            )
        )
        node.stop(1.5)

        print("[straight] 底盘 vx=0.5 m/s，持续 3.0 s", flush=True)
        windows.append(
            node.run_phase(
                "straight",
                3.0,
                lambda _elapsed: node.send_command(DRIVE_SPEED_MPS, 0.0),
                trim_start_s=0.5,
                trim_end_s=0.3,
            )
        )
        node.stop(1.0)

        print("[spin] 底盘 wz=0.8 rad/s，持续 3.0 s", flush=True)
        windows.append(
            node.run_phase(
                "spin",
                3.0,
                lambda _elapsed: node.send_command(0.0, 0.0, SPIN_SPEED_RADPS),
                trim_start_s=0.5,
                trim_end_s=0.3,
            )
        )
        node.stop(1.0)

        print("[approach] 朝 obstacle_mid 驶近", flush=True)
        if not node.approach_obstacle():
            failures.append(
                f"approach: 20 s 内未接触 obstacle_mid，最终距离 {node.distance_to_obstacle():.3f} m"
            )
        else:
            print(
                f"  接触距离 {node.distance_to_obstacle():.3f} m；进入稳定顶住段",
                flush=True,
            )
            windows.append(
                node.run_phase(
                    "push",
                    3.0,
                    node.drive_toward_obstacle,
                    trim_start_s=0.7,
                    trim_end_s=0.3,
                )
            )
        node.stop(1.0)

        guard_ok, guard_reason = node.gt_guard.check()
        if not guard_ok:
            failures.append(guard_reason)

        results = [
            _phase_metrics(node.imu_samples, node.truth_samples, window)
            for window in windows
        ]
        print("\n================ IMU 一致性结果 ================")
        for metrics in results:
            if metrics["paired_samples"] == 0:
                print(
                    f"{metrics['phase']:8s} paired=0 "
                    f"(imu={metrics['imu_samples']}, truth={metrics['truth_samples']})"
                )
            else:
                print(
                    f"{metrics['phase']:8s} n={metrics['paired_samples']:4d}  "
                    f"acc err med/P95/max="
                    f"{metrics['acc_error_median_mps2']:.3f}/"
                    f"{metrics['acc_error_p95_mps2']:.3f}/"
                    f"{metrics['acc_error_max_mps2']:.3f} m/s²  "
                    f"gyro med/P95={metrics['gyro_error_median_radps']:.4f}/"
                    f"{metrics['gyro_error_p95_radps']:.4f} rad/s  "
                    f"|a| actual/truth med="
                    f"{metrics['actual_acc_norm_median_mps2']:.3f}/"
                    f"{metrics['expected_acc_norm_median_mps2']:.3f}"
                )
            failures.extend(_metric_failures(metrics))

        summary = {
            "profile": profile_name,
            "thresholds": {
                "min_paired_samples": MIN_PAIRED_SAMPLES,
                "acc_median_mps2": MAX_ACC_MEDIAN_ERROR_MPS2,
                "acc_p95_mps2": MAX_ACC_P95_ERROR_MPS2,
                "gyro_median_radps": MAX_GYRO_MEDIAN_ERROR_RADPS,
                "gyro_p95_radps": MAX_GYRO_P95_ERROR_RADPS,
            },
            "ground_truth": node.gt_guard.describe(),
            "phases": results,
            "failures": failures,
        }
        if output_path:
            path = Path(output_path)
            path.parent.mkdir(parents=True, exist_ok=True)
            path.write_text(
                json.dumps(summary, ensure_ascii=False, indent=2), encoding="utf-8"
            )
            print(f"结果已写入 {path}")

        if failures:
            print("\nFAIL: IMU 与 link 真值运动不一致：")
            for failure in failures:
                print(f"  - {failure}")
            return 1

        print("\nPASS: 五个工况的加速度与角速度均和 IMU link 真值一致")
        return 0
    finally:
        for _ in range(5):
            node.send_command(0.0, 0.0)
            node.send_gimbal(0.0)
            rclpy.spin_once(node, timeout_sec=0.02)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    sys.exit(main())
