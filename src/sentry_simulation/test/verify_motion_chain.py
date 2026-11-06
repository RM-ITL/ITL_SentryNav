#!/usr/bin/env python3
"""绕过 Nav2，按段核对速度、真值、LIO odom 与 TF 的运动方向。"""

import math
import statistics
import sys
import time
from dataclasses import dataclass

import rclpy
from sentry_simulation.command_rate import CommandRate
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data
from sentry_simulation.ground_truth_guard import GroundTruthGuard
from tf2_ros import Buffer, TransformListener


READY_TIMEOUT_S = 70.0
LOCALIZATION_SETTLE_S = 5.0
COMMAND_RATE_HZ = 30.0
COMMAND_DURATION_S = 1.5
STOP_SETTLE_S = 1.0


@dataclass(frozen=True)
class Pose2:
    x: float
    y: float


@dataclass(frozen=True)
class MotionCase:
    name: str
    vx: float
    vy: float


CASES = (
    MotionCase("纯 vx", 0.40, 0.00),
    MotionCase("纯 vy", 0.00, 0.40),
    MotionCase("斜向", 0.28, -0.28),
)


def delta(start: Pose2, end: Pose2) -> tuple[float, float]:
    return end.x - start.x, end.y - start.y


def project(displacement: tuple[float, float], unit: tuple[float, float]) -> tuple[float, float]:
    dx, dy = displacement
    ux, uy = unit
    return dx * ux + dy * uy, -dx * uy + dy * ux


class MotionChainVerifier:
    def __init__(self, node) -> None:
        self._node = node
        self._gt = None
        self._odom = None
        self._tf = None
        self._capture_output = False
        self._output_samples: list[tuple[float, float]] = []
        self._gt_guard = GroundTruthGuard(node)

        self._publisher = node.create_publisher(Twist, "/cmd_vel_sim", 10)
        node.create_subscription(
            Twist, "/cmd_vel_chassis_sim", self._on_output, qos_profile_sensor_data
        )
        node.create_subscription(
            Odometry, "/sim/odometry_gt", self._on_gt, qos_profile_sensor_data
        )
        node.create_subscription(Odometry, "/odom", self._on_odom, qos_profile_sensor_data)

        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, node)

    def _on_output(self, msg: Twist) -> None:
        if self._capture_output:
            self._output_samples.append((msg.linear.x, msg.linear.y))

    def _on_gt(self, msg: Odometry) -> None:
        # 先过守卫再存值：bridge 断开后仍会有 transient_local 缓存，
        # 只看"有没有 self._gt"分辨不出真值是否还在更新。
        self._gt_guard.observe(msg)
        self._gt = Pose2(msg.pose.pose.position.x, msg.pose.pose.position.y)

    def _on_odom(self, msg: Odometry) -> None:
        self._odom = Pose2(msg.pose.pose.position.x, msg.pose.pose.position.y)

    def _update_tf(self) -> None:
        try:
            transform = self._tf_buffer.lookup_transform(
                "map", "fake_yaw_base", rclpy.time.Time()
            )
        except Exception:
            return
        self._tf = Pose2(
            transform.transform.translation.x,
            transform.transform.translation.y,
        )

    def _publish(self, vx: float, vy: float) -> None:
        msg = Twist()
        msg.linear.x = vx
        msg.linear.y = vy
        self._publisher.publish(msg)

    def spin_for(self, duration_s: float, vx: float = 0.0, vy: float = 0.0) -> None:
        deadline = time.monotonic() + duration_s
        if not hasattr(self, "command_rate"):
            self.command_rate = CommandRate(COMMAND_RATE_HZ)
        period = 1.0 / COMMAND_RATE_HZ
        while time.monotonic() < deadline:
            if self.command_rate.due(time.monotonic()):
                self._publish(vx, vy)
            rclpy.spin_once(self._node, timeout_sec=period)
            self._update_tf()

    def wait_ready(self) -> bool:
        deadline = time.monotonic() + READY_TIMEOUT_S
        next_report = time.monotonic()
        while time.monotonic() < deadline:
            self.spin_for(0.1)
            ready = self._gt is not None and self._odom is not None and self._tf is not None
            if ready:
                print(f"定位链就绪，静置 {LOCALIZATION_SETTLE_S:.0f}s 后开始探测...")
                self.spin_for(LOCALIZATION_SETTLE_S)
                return True
            if time.monotonic() >= next_report:
                print(
                    "等待输入："
                    f"gt={'有' if self._gt else '无'}，"
                    f"odom={'有' if self._odom else '无'}，"
                    f"TF={'有' if self._tf else '无'}"
                )
                next_report = time.monotonic() + 5.0
        return False

    def ground_truth_status(self) -> str:
        return self._gt_guard.describe()

    def poses(self) -> dict[str, Pose2]:
        self._update_tf()
        if self._gt is None or self._odom is None or self._tf is None:
            raise RuntimeError("位姿源在探测期间丢失")
        return {"真值": self._gt, "LIO odom": self._odom, "TF": self._tf}

    def run_case(self, case: MotionCase) -> list[str]:
        start = self.poses()
        self._output_samples.clear()
        self._capture_output = True
        self.spin_for(COMMAND_DURATION_S, case.vx, case.vy)
        self._capture_output = False
        self.spin_for(STOP_SETTLE_S)
        end = self.poses()

        speed = math.hypot(case.vx, case.vy)
        unit = case.vx / speed, case.vy / speed
        expected_distance = speed * COMMAND_DURATION_S
        displacements = {name: delta(start[name], end[name]) for name in start}
        projections = {name: project(value, unit) for name, value in displacements.items()}

        if self._output_samples:
            output_vx = statistics.median(sample[0] for sample in self._output_samples)
            output_vy = statistics.median(sample[1] for sample in self._output_samples)
        else:
            output_vx = output_vy = float("nan")

        print(f"\n[{case.name}] 输入=({case.vx:+.3f}, {case.vy:+.3f}) m/s")
        print(
            f"  executor 输出中位数=({output_vx:+.3f}, {output_vy:+.3f})，"
            f"样本={len(self._output_samples)}"
        )
        for name in ("真值", "LIO odom", "TF"):
            dx, dy = displacements[name]
            along, cross = projections[name]
            print(
                f"  {name:8s} Δ=({dx:+.3f}, {dy:+.3f}) m，"
                f"纵向={along:+.3f}，横向={cross:+.3f}"
            )

        failures = []
        # 真值新鲜度必须先判：下面所有尺度判据都以真值位移为分母，
        # 陈旧缓存会让分母趋零、比值失真，而且**不会报错**。
        gt_ok, gt_why = self._gt_guard.check()
        if not gt_ok:
            failures.append(gt_why)
        if not self._output_samples:
            failures.append("没有收到 /cmd_vel_chassis_sim")
        elif math.hypot(output_vx - case.vx, output_vy - case.vy) > 0.03:
            failures.append("executor 输出与输入不一致（零云台角下应为恒等变换）")

        gt_along, gt_cross = projections["真值"]
        if not 0.75 * expected_distance <= gt_along <= 1.15 * expected_distance:
            failures.append(
                f"仿真真值纵向位移 {gt_along:.3f} m 偏离期望 {expected_distance:.3f} m"
            )
        if abs(gt_cross) > 0.08:
            failures.append(f"仿真真值已出现 {gt_cross:.3f} m 横向偏移")

        odom_along, odom_cross = projections["LIO odom"]
        if gt_along > 0.1 and not 0.65 <= odom_along / gt_along <= 1.35:
            failures.append(
                f"LIO 纵向尺度是真值的 {odom_along / gt_along:.3f} 倍，超出 [0.65, 1.35]"
            )
        direction_error_deg = math.degrees(math.atan2(abs(odom_cross), max(odom_along, 1e-9)))
        if odom_along <= 0.0 or direction_error_deg > 12.0:
            failures.append(f"LIO 运动方向偏差 {direction_error_deg:.2f}°")

        odom_delta = displacements["LIO odom"]
        tf_delta = displacements["TF"]
        if math.hypot(tf_delta[0] - odom_delta[0], tf_delta[1] - odom_delta[1]) > 0.05:
            failures.append("TF 位移与 /odom 位移不一致")
        return failures


def main() -> int:
    rclpy.init()
    node = rclpy.create_node("verify_motion_chain")
    verifier = MotionChainVerifier(node)

    try:
        if not verifier.wait_ready():
            print(
                "FAIL: 诊断环境未就绪；应先启动 motion_probe_bringup.launch.py，"
                "并确认 Point-LIO 正常输出。"
            )
            return 2

        all_failures = []
        for case in CASES:
            failures = verifier.run_case(case)
            all_failures.extend(f"{case.name}: {failure}" for failure in failures)

        verifier.spin_for(0.5)
        print()
        if all_failures:
            print("FAIL: 运动链判据未通过：")
            for failure in all_failures:
                print(f"  - {failure}")
            return 1

        print(verifier.ground_truth_status())
        print("PASS: 三组输入的 executor、仿真真值、LIO odom 与 TF 方向/尺度一致")
        return 0
    finally:
        verifier.spin_for(0.3)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    sys.exit(main())
