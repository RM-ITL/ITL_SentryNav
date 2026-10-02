#!/usr/bin/env python3
# pyright: reportMissingImports=false, reportAttributeAccessIssue=false

"""验证 Ignition 点云的伪逐点时间不会制造 Point-LIO 的虚假扫描末端。

Ignition gpu_lidar 给出的是带接近当前 header.stamp 的离散快照，并没有真实逐点采样时刻。
sim_cloud_adapter 仍须写一个正的 ``time`` 以使 Point-LIO 走 given_offset_time 分支，但若把
它伪造成 0.1 s 扫描，Point-LIO 会按 ``header + max(time)`` 给 odom 打未来 0.1 s 的戳。

本判据不把消息到达时间当测量时间。它分别断言：

1. 原始 cloud header 接近当前 sim time，adapter 保留 header；
2. Point-LIO 的输出戳闭合为 cloud header + 最大逐点 time；
3. pose_adapter 的 /odom 沿用 Point-LIO 原始戳；
4. 固定命令前基线后，零时移轨迹残差必须足够小；只有非零时移能显著解释该残差时才报错。

第 4 项不能用“首次位移超过阈值”的起动时刻代替：10 Hz 采样和位移阈值会把动力学响应
量化成假延迟。也不允许为每个候选时移重新拟合平移，否则会把末端对齐伪装成时钟对齐。

用法（新鲜会话，力控避免 VelocityControl 的 IMU 非物理输入干扰轨迹）：

    ros2 launch sentry_simulation simulation_bringup.launch.py drive_profile:=force \\
      headless:=true use_rviz:=false
    ros2 run sentry_simulation verify_timestamp_alignment --ros-args -p use_sim_time:=true
"""

import bisect
import math
import statistics
import sys
import time
from collections import defaultdict

import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2
from sentry_simulation.ground_truth_guard import GroundTruthGuard
from sentry_simulation.timestamp_alignment import (
    has_material_nonzero_time_shift,
    rms_reduction_ratio,
    scan_fixed_baseline_time_shift,
)


READY_TIMEOUT_S = 75.0
SETTLE_S = 2.0
COMMAND_DURATION_S = 2.5
STOP_CAPTURE_S = 2.0
COMMAND_RATE_HZ = 30.0
MIN_MESSAGES = 8
MIN_STAMP_PAIRS = 8

# 这些是本机 Fortress + 10 Hz gpu_lidar 的回归门限，而非真实传感器延迟规格。
MAX_RAW_CLOUD_AGE_P95_S = 0.05
MAX_ADAPTER_STAMP_ERROR_P95_S = 0.001
MAX_LIO_END_STAMP_ERROR_P95_S = 0.003
MAX_LIO_MINUS_CLOUD_HEADER_P95_S = 0.003
MAX_ADAPTER_ODOM_STAMP_ERROR_P95_S = 0.001
# header 戳闭合是时间语义的硬门；轨迹扫描还会混入 LIO 的计算到达延迟、控制响应和 10 Hz
# 量化。只有超过半帧且能解释至少一半零时移残差的非零最优点，才是实质性错位。
MAX_MATERIAL_SHIFT_S = 0.05
MIN_MATERIAL_SHIFT_RMS_REDUCTION = 0.50
MAX_BEST_RMS_M = 0.015
MAX_ZERO_SHIFT_RMS_M = 0.020


def _stamp_ns(message) -> int:
    return message.header.stamp.sec * 1_000_000_000 + message.header.stamp.nanosec


def _seconds(nanoseconds: int | float) -> float:
    return float(nanoseconds) * 1e-9


def _percentile(values: list[float], fraction: float) -> float:
    if not values:
        return float("nan")
    ordered = sorted(values)
    return ordered[round((len(ordered) - 1) * fraction)]


class TimestampAlignmentVerifier(Node):
    def __init__(self) -> None:
        super().__init__("verify_timestamp_alignment")
        self.records: dict[str, list[dict]] = defaultdict(list)
        self.command_start_ns: int | None = None
        self.command_stop_ns: int | None = None
        self.gt_guard = GroundTruthGuard(self)

        self.create_subscription(
            PointCloud2,
            "/livox/lidar/pointcloud_raw",
            self._on_raw_cloud,
            qos_profile_sensor_data,
        )
        self.create_subscription(
            PointCloud2,
            "/livox/lidar/pointcloud",
            self._on_cloud,
            qos_profile_sensor_data,
        )
        self.create_subscription(
            Odometry, "/sim/odometry_gt", self._on_gt, qos_profile_sensor_data
        )
        self.create_subscription(
            Odometry,
            "/aft_mapped_to_init",
            self._on_lio_raw,
            qos_profile_sensor_data,
        )
        self.create_subscription(Odometry, "/odom", self._on_odom, qos_profile_sensor_data)
        # Enter upstream of adapter and gate; publishing at the adapter's output competes
        # with its zero commands and previously let a stationary run pass the RMS checks.
        self.command_pub = self.create_publisher(Twist, "/cmd_vel_nav2_result", 10)

    def _receipt(self, message) -> dict:
        return {
            "stamp_ns": _stamp_ns(message),
            "receipt_sim_ns": self.get_clock().now().nanoseconds,
        }

    @staticmethod
    def _time_max_s(message: PointCloud2) -> float | None:
        time_field = next((field for field in message.fields if field.name == "time"), None)
        if time_field is None or message.point_step == 0 or not message.data:
            return None
        point_count = len(message.data) // message.point_step
        if point_count == 0:
            return None
        values = np.ndarray(
            shape=(point_count,),
            dtype=np.dtype("<f4"),
            buffer=message.data,
            offset=time_field.offset,
            strides=(message.point_step,),
        )
        finite = values[np.isfinite(values)]
        return float(finite.max()) if finite.size else None

    def _on_raw_cloud(self, message: PointCloud2) -> None:
        self.records["raw_cloud"].append(self._receipt(message))

    def _on_cloud(self, message: PointCloud2) -> None:
        record = self._receipt(message)
        record["time_max_s"] = self._time_max_s(message)
        self.records["cloud"].append(record)

    @staticmethod
    def _pose_record(message: Odometry, record: dict) -> dict:
        position = message.pose.pose.position
        record["x"] = position.x
        record["y"] = position.y
        q = message.pose.pose.orientation
        record['yaw'] = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
        return record

    def _on_gt(self, message: Odometry) -> None:
        self.gt_guard.observe(message)
        self.records["gt"].append(self._pose_record(message, self._receipt(message)))

    def _on_lio_raw(self, message: Odometry) -> None:
        self.records["lio_raw"].append(self._pose_record(message, self._receipt(message)))

    def _on_odom(self, message: Odometry) -> None:
        self.records["odom"].append(self._pose_record(message, self._receipt(message)))

    def _ready(self) -> bool:
        return self.get_clock().now().nanoseconds > 0 and all(
            len(self.records[name]) >= MIN_MESSAGES
            for name in ("raw_cloud", "cloud", "gt", "lio_raw", "odom")
        )

    def _spin_for_sim_time(self, duration_s: float, vx: float = 0.0) -> None:
        start_ns = self.get_clock().now().nanoseconds
        target_ns = start_ns + round(duration_s * 1_000_000_000)
        deadline = time.monotonic() + max(20.0, duration_s * 8.0)
        next_publish = 0.0
        while rclpy.ok() and self.get_clock().now().nanoseconds < target_ns:
            if time.monotonic() >= next_publish:
                command = Twist()
                command.linear.x = vx
                self.command_pub.publish(command)
                next_publish = time.monotonic() + 1.0 / COMMAND_RATE_HZ
            rclpy.spin_once(self, timeout_sec=0.02)
            if time.monotonic() > deadline:
                raise TimeoutError(f"仿真时钟未在 {duration_s:.1f} s 阶段内推进")

    def run(self) -> None:
        deadline = time.monotonic() + READY_TIMEOUT_S
        next_report = 0.0
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.05)
            if self._ready():
                break
            if time.monotonic() >= next_report:
                counts = ", ".join(
                    f"{name}={len(self.records[name])}"
                    for name in ("raw_cloud", "cloud", "gt", "lio_raw", "odom")
                )
                print(f"等待时间线就绪：{counts}", flush=True)
                next_report = time.monotonic() + 5.0
        else:
            raise TimeoutError("未同时收到原始/适配点云、真值、Point-LIO 原始 odom 和 /odom")

        print(f"输入齐全，静置 {SETTLE_S:.1f} s 后执行 +x 步进。", flush=True)
        self._spin_for_sim_time(SETTLE_S)
        self.command_start_ns = self.get_clock().now().nanoseconds
        self._spin_for_sim_time(COMMAND_DURATION_S, vx=0.4)
        self.command_stop_ns = self.get_clock().now().nanoseconds
        self._spin_for_sim_time(STOP_CAPTURE_S)

    @staticmethod
    def _age_stats(records: list[dict]) -> dict:
        ages = [
            _seconds(record["receipt_sim_ns"] - record["stamp_ns"])
            for record in records
        ]
        return {
            "count": len(ages),
            "median_s": statistics.median(ages),
            "p95_s": _percentile(ages, 0.95),
        }

    @staticmethod
    def _nearest_stamp_delta(
        left: list[dict], right: list[dict], max_pair_gap_s: float
    ) -> dict:
        """只统计两侧都观察到的同一 header，不能把 Best Effort 丢帧配到邻帧。"""
        if not left or not right:
            return {"paired": 0}
        right_stamps = sorted(record["stamp_ns"] for record in right)
        deltas = []
        for record in left:
            index = bisect.bisect_left(right_stamps, record["stamp_ns"])
            candidates = [item for item in (index - 1, index) if 0 <= item < len(right_stamps)]
            if candidates:
                closest = min(candidates, key=lambda item: abs(right_stamps[item] - record["stamp_ns"]))
                delta_s = _seconds(record["stamp_ns"] - right_stamps[closest])
                if abs(delta_s) <= max_pair_gap_s:
                    deltas.append(delta_s)
        if not deltas:
            return {"paired": 0}
        return {
            "paired": len(deltas),
            "median_s": statistics.median(deltas),
            "p95_abs_s": _percentile([abs(value) for value in deltas], 0.95),
        }

    def _cloud_to_lio_end_stamp(self) -> dict:
        cloud = [record for record in self.records["cloud"] if record["time_max_s"] is not None]
        lio = self.records["lio_raw"]
        if not cloud or not lio:
            return {"paired": 0}
        expected = sorted(
            (record["stamp_ns"] + round(record["time_max_s"] * 1_000_000_000), record)
            for record in cloud
        )
        expected_stamps = [item[0] for item in expected]
        end_errors = []
        lio_minus_header = []
        for record in lio:
            index = bisect.bisect_left(expected_stamps, record["stamp_ns"])
            candidates = [item for item in (index - 1, index) if 0 <= item < len(expected_stamps)]
            if not candidates:
                continue
            closest = min(candidates, key=lambda item: abs(expected_stamps[item] - record["stamp_ns"]))
            expected_stamp, source = expected[closest]
            end_error_s = _seconds(record["stamp_ns"] - expected_stamp)
            if abs(end_error_s) > MAX_LIO_END_STAMP_ERROR_P95_S:
                continue
            end_errors.append(end_error_s)
            lio_minus_header.append(_seconds(record["stamp_ns"] - source["stamp_ns"]))
        if not end_errors:
            return {"paired": 0}
        return {
            "paired": len(end_errors),
            "end_error_median_s": statistics.median(end_errors),
            "end_error_p95_abs_s": _percentile([abs(value) for value in end_errors], 0.95),
            "lio_minus_cloud_header_median_s": statistics.median(lio_minus_header),
            "lio_minus_cloud_header_p95_s": _percentile(lio_minus_header, 0.95),
        }

    def _trajectory_scan(self, stream_name: str):
        if self.command_start_ns is None or self.command_stop_ns is None:
            return None
        # camera_init/odom axes need not equal Gazebo world axes (notably inverted_520).
        # Align using only pre-motion body-reference orientations, never fit moving positions.
        def baseline_yaw(name):
            values = [r['yaw'] for r in self.records[name]
                      if self.command_start_ns-1_000_000_000 <= r['stamp_ns'] < self.command_start_ns]
            if len(values) < 3:
                raise ValueError('缺少命令前朝向基线')
            return math.atan2(sum(math.sin(y) for y in values),sum(math.cos(y) for y in values))
        self.alignment_yaw = baseline_yaw('gt')-baseline_yaw('odom')
        return scan_fixed_baseline_time_shift(
            [
                (record["stamp_ns"], record["x"], record["y"])
                for record in self.records["gt"]
            ],
            [
                (record["stamp_ns"], record["x"], record["y"])
                for record in self.records[stream_name]
            ],
            baseline_start_ns=self.command_start_ns - 1_000_000_000,
            baseline_end_ns=self.command_start_ns,
            window_start_ns=self.command_start_ns,
            window_end_ns=self.command_stop_ns + round(STOP_CAPTURE_S * 1_000_000_000),
            candidate_shifts_s=[step / 1000.0 for step in range(-250, 151, 5)],
            estimate_yaw_offset_rad=self.alignment_yaw,
        )

    def summarize(self) -> dict:
        return {
            "ages": {
                name: self._age_stats(self.records[name])
                for name in ("raw_cloud", "cloud", "lio_raw", "odom")
            },
            "adapter_stamp": self._nearest_stamp_delta(
                self.records["cloud"],
                self.records["raw_cloud"],
                MAX_ADAPTER_STAMP_ERROR_P95_S,
            ),
            "cloud_to_lio": self._cloud_to_lio_end_stamp(),
            "lio_to_odom_stamp": self._nearest_stamp_delta(
                self.records["odom"],
                self.records["lio_raw"],
                MAX_ADAPTER_ODOM_STAMP_ERROR_P95_S,
            ),
            "trajectory": {
                name: self._trajectory_scan(name) for name in ("lio_raw", "odom")
            },
        }


def _print_summary(summary: dict, gt_guard: GroundTruthGuard) -> None:
    print("\n时间戳对齐摘要：")
    for name, stats in summary["ages"].items():
        print(
            f"  {name:10s} n={stats['count']:3d} "
            f"header 到达年龄 med/P95={stats['median_s']:.4f}/{stats['p95_s']:.4f} s"
        )
    cloud_to_lio = summary["cloud_to_lio"]
    print(
        "  cloud -> LIO："
        f"配对 {cloud_to_lio['paired']}，"
        f"末端戳误差 P95={cloud_to_lio.get('end_error_p95_abs_s', float('nan')):.6f} s，"
        f"LIO-cloud header P95={cloud_to_lio.get('lio_minus_cloud_header_p95_s', float('nan')):.6f} s"
    )
    lio_to_odom = summary["lio_to_odom_stamp"]
    print(
        "  LIO -> /odom："
        f"配对 {lio_to_odom['paired']}，"
        f"戳差 P95={lio_to_odom.get('p95_abs_s', float('nan')):.6f} s"
    )
    for name, scan in summary["trajectory"].items():
        if scan is None:
            print(f"  {name:10s} 轨迹时移：样本不足、覆盖有缺口或有效位移不足 0.10 m")
            continue
        print(
            f"  {name:10s} 轨迹时移：δ=0 RMS={scan.zero_shift.fixed_rms_m:.4f} m；"
            f"固定基线最优 δ={scan.best_fixed.shift_s:+.3f} s，"
            f"RMS={scan.best_fixed.fixed_rms_m:.4f} m，"
            f"残差下降={rms_reduction_ratio(scan):.1%}；"
            f"比例拟合 scale={scan.best_scaled.scale:.4f}"
        )
    print(f"  真值状态：{gt_guard.describe()}")


def _check(summary: dict, gt_guard: GroundTruthGuard) -> list[str]:
    failures = []

    raw_age = summary["ages"]["raw_cloud"]
    if raw_age["p95_s"] > MAX_RAW_CLOUD_AGE_P95_S:
        failures.append(
            f"原始 cloud header 到达年龄 P95={raw_age['p95_s']:.3f} s，"
            f"超过 {MAX_RAW_CLOUD_AGE_P95_S:.3f} s"
        )

    adapter_stamp = summary["adapter_stamp"]
    if adapter_stamp["paired"] < MIN_STAMP_PAIRS:
        failures.append("原始与适配点云无法按 header.stamp 配对")
    elif adapter_stamp["p95_abs_s"] > MAX_ADAPTER_STAMP_ERROR_P95_S:
        failures.append(
            f"adapter 改写了 cloud header，P95 戳差 {adapter_stamp['p95_abs_s']:.6f} s"
        )

    cloud_to_lio = summary["cloud_to_lio"]
    if cloud_to_lio["paired"] < MIN_STAMP_PAIRS:
        failures.append("适配点云与 Point-LIO 输出无法按扫描末端戳配对")
    else:
        if cloud_to_lio["end_error_p95_abs_s"] > MAX_LIO_END_STAMP_ERROR_P95_S:
            failures.append(
                "Point-LIO 输出戳未闭合为 cloud header + 最大逐点 time："
                f"P95={cloud_to_lio['end_error_p95_abs_s']:.6f} s"
            )
        if cloud_to_lio["lio_minus_cloud_header_p95_s"] > MAX_LIO_MINUS_CLOUD_HEADER_P95_S:
            failures.append(
                "Point-LIO 相对 cloud header 的未来戳过大："
                f"P95={cloud_to_lio['lio_minus_cloud_header_p95_s']:.6f} s；"
                "检查 sim_point_time_span_s 是否又伪造成完整扫描周期"
            )

    lio_to_odom = summary["lio_to_odom_stamp"]
    if lio_to_odom["paired"] < MIN_STAMP_PAIRS:
        failures.append("Point-LIO 原始 odom 与 /odom 无法按戳配对")
    elif lio_to_odom["p95_abs_s"] > MAX_ADAPTER_ODOM_STAMP_ERROR_P95_S:
        failures.append(
            f"pose_adapter 改写了 odom header，P95 戳差 {lio_to_odom['p95_abs_s']:.6f} s"
        )

    for name, scan in summary["trajectory"].items():
        if scan is None:
            failures.append(f"{name} 的轨迹样本/覆盖不足或有效位移不足 0.10 m，无法判定 header 时移")
            continue
        if has_material_nonzero_time_shift(
            scan,
            max_abs_shift_s=MAX_MATERIAL_SHIFT_S,
            min_rms_reduction_ratio=MIN_MATERIAL_SHIFT_RMS_REDUCTION,
        ):
            failures.append(
                f"{name} 固定基线最佳时移 {scan.best_fixed.shift_s:+.3f} s，"
                f"且相对零时移残差下降 {rms_reduction_ratio(scan):.1%}；"
                "这不是平坦噪声区，检查测量时间语义和估计器状态时刻"
            )
        if scan.best_fixed.fixed_rms_m > MAX_BEST_RMS_M:
            failures.append(
                f"{name} 最佳固定基线 RMS={scan.best_fixed.fixed_rms_m:.3f} m，"
                f"超过 {MAX_BEST_RMS_M:.3f} m"
            )
        if scan.zero_shift.fixed_rms_m > MAX_ZERO_SHIFT_RMS_M:
            failures.append(
                f"{name} 零时移 RMS={scan.zero_shift.fixed_rms_m:.3f} m，"
                f"超过 {MAX_ZERO_SHIFT_RMS_M:.3f} m"
            )

    gt_ok, gt_why = gt_guard.check()
    if not gt_ok:
        failures.append(gt_why)
    return failures


def main() -> int:
    rclpy.init()
    node = TimestampAlignmentVerifier()
    try:
        node.run()
        summary = node.summarize()
        print(f'命令前坐标朝向对齐：{node.alignment_yaw:+.6f} rad（不使用运动轨迹拟合）')
        _print_summary(summary, node.gt_guard)
        failures = _check(summary, node.gt_guard)
        if failures:
            print("\nFAIL: 时间戳对齐判据未通过：")
            for failure in failures:
                print(f"  - {failure}")
            return 1
        print("\nPASS: 点云、Point-LIO 与 pose_adapter 的测量时间语义闭合")
        return 0
    except Exception as error:
        print(f"FAIL: {error}", file=sys.stderr)
        return 2
    finally:
        if rclpy.ok():
            node.command_pub.publish(Twist())
            rclpy.spin_once(node, timeout_sec=0.05)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    sys.exit(main())
