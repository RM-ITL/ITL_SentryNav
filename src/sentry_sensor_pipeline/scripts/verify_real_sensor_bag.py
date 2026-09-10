#!/usr/bin/env python3
"""Validate the first stationary Mid360 bag before localization or mapping.

This checker intentionally reads an offline bag. It does not launch ROS nodes or
control the vehicle. A pass covers stream, timestamp, frame, stationary IMU,
software TF, and visible floor geometry. It cannot prove the horizontal mount
offset, yaw convention, or which mechanical assembly the sensor follows.
"""

from __future__ import annotations

import argparse
from dataclasses import dataclass, field
import math
from pathlib import Path
import sys
from typing import Dict, Iterable, List, Optional, Sequence, Set, Tuple

import numpy as np


EXPECTED_TYPES = {
    "/livox/lidar": "livox_ros_driver2/msg/CustomMsg",
    "/livox/lidar/pointcloud": "sensor_msgs/msg/PointCloud2",
    "/livox/imu": "sensor_msgs/msg/Imu",
    "/sensor/mid360/imu": "sensor_msgs/msg/Imu",
    "/sensor/mid360/health": "sentry_interfaces/msg/SensorHealth",
    "/tf_static": "tf2_msgs/msg/TFMessage",
}

RATE_LIMITS_HZ = {
    "/livox/lidar": (5.0, 15.0),
    "/livox/lidar/pointcloud": (5.0, 15.0),
    "/livox/imu": (100.0, 260.0),
    "/sensor/mid360/imu": (100.0, 260.0),
    "/sensor/mid360/health": (5.0, 15.0),
}

MIN_STREAM_DURATION_S = 45.0
MAX_MEDIAN_HEADER_DELAY_S = 0.10
MAX_P99_HEADER_DELAY_S = 0.50
MAX_FLOOR_HEIGHT_ERROR_M = 0.03

# 本检查器针对当前 10 Hz 组帧配置。header 是首点时刻，不能把约 100 ms
# 的测量跨度算作组帧完成后的延迟；同时限制跨度，防止异常 offset 掩盖陈旧数据。
LIDAR_TOPICS = {"/livox/lidar", "/livox/lidar/pointcloud"}
MAX_LIDAR_FRAME_SPAN_NS = 200_000_000
# PointCloud2 用 float64 表达绝对纳秒，当前纪元的量化步长约 256 ns。
FIRST_POINT_STAMP_TOLERANCE_NS = 1024

# sensor_msgs/PointField constants: UINT8=2, FLOAT32=7, FLOAT64=8.
# This is the exact 26-byte mixed layout emitted by this Livox driver fork.
EXPECTED_CLOUD_LAYOUT = {
    "x": (0, 7, 1),
    "y": (4, 7, 1),
    "z": (8, 7, 1),
    "intensity": (12, 7, 1),
    "tag": (16, 2, 1),
    "line": (17, 2, 1),
    "timestamp": (18, 8, 1),
}

EXPECTED_TFS = {
    ("big_yaw_link", "mid360_frame"): (
        np.array([0.0, 0.0, 0.16]),
        np.array([[0.0, -1.0, 0.0], [-1.0, 0.0, 0.0], [0.0, 0.0, -1.0]]),
    ),
    ("mid360_frame", "mid360_imu_frame"): (
        np.array([0.011, 0.02329, -0.04412]),
        np.eye(3),
    ),
    ("fake_yaw_base", "mid360_imu_level_frame"): (
        np.array([-0.02329, -0.011, 0.40412]),
        np.eye(3),
    ),
    ("fake_yaw_base", "mid360_imu_ground_frame"): (
        np.array([-0.02329, -0.011, -0.16]),
        np.eye(3),
    ),
}


@dataclass
class StreamEvidence:
    record_ns: List[int] = field(default_factory=list)
    header_record_ns: List[Tuple[int, int]] = field(default_factory=list)
    frames: Set[str] = field(default_factory=set)
    # 与 header_record_ns 逐帧对应；None 表示逐点时间未通过格式/范围检查。
    lidar_end_ns: List[Optional[int]] = field(default_factory=list)

    def observe_record(self, record_ns: int) -> None:
        self.record_ns.append(record_ns)

    def observe_header(self, header_ns: int, record_ns: int, frame: str) -> None:
        self.header_record_ns.append((header_ns, record_ns))
        self.frames.add(frame)


@dataclass(frozen=True)
class ImuSample:
    stamp_ns: int
    acceleration: Tuple[float, float, float]
    angular_velocity: Tuple[float, float, float]


@dataclass(frozen=True)
class TransformSample:
    translation: Tuple[float, float, float]
    rotation: Tuple[float, float, float, float]


@dataclass
class BagEvidence:
    topic_types: Dict[str, str] = field(default_factory=dict)
    streams: Dict[str, StreamEvidence] = field(
        default_factory=lambda: {topic: StreamEvidence() for topic in EXPECTED_TYPES}
    )
    raw_imu: List[ImuSample] = field(default_factory=list)
    normalized_imu: List[ImuSample] = field(default_factory=list)
    health: List[Tuple[int, bool, bool, str, str]] = field(default_factory=list)
    transforms: Dict[Tuple[str, str], List[TransformSample]] = field(default_factory=dict)
    custom_point_counts: List[int] = field(default_factory=list)
    custom_payload_errors: int = 0
    cloud_point_counts: List[int] = field(default_factory=list)
    cloud_field_sets: List[Set[str]] = field(default_factory=list)
    cloud_layout_valid: List[bool] = field(default_factory=list)
    ground_chunks: List[np.ndarray] = field(default_factory=list)


@dataclass(frozen=True)
class CheckResult:
    name: str
    passed: bool
    detail: str


def _stamp_ns(stamp) -> int:
    return int(stamp.sec) * 1_000_000_000 + int(stamp.nanosec)


def _clean_frame(frame: str) -> str:
    return frame.lstrip("/")


def _quaternion_matrix(rotation: Sequence[float]) -> np.ndarray:
    x, y, z, w = (float(value) for value in rotation)
    norm = math.sqrt(x * x + y * y + z * z + w * w)
    if not math.isfinite(norm) or norm < 1e-12:
        raise ValueError("zero or non-finite quaternion")
    if abs(norm - 1.0) > 1e-3:
        raise ValueError(f"non-unit quaternion (norm={norm})")
    x, y, z, w = x / norm, y / norm, z / norm, w / norm
    return np.array(
        [
            [1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - z * w), 2.0 * (x * z + y * w)],
            [2.0 * (x * y + z * w), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - x * w)],
            [2.0 * (x * z - y * w), 2.0 * (y * z + x * w), 1.0 - 2.0 * (x * x + y * y)],
        ],
        dtype=float,
    )


def _pointcloud_layout_valid(cloud) -> bool:
    fields = {
        item.name: (int(item.offset), int(item.datatype), int(item.count))
        for item in cloud.fields
    }
    expected_size = int(cloud.row_step) * int(cloud.height)
    return (
        len(cloud.fields) == len(EXPECTED_CLOUD_LAYOUT)
        and fields == EXPECTED_CLOUD_LAYOUT
        and int(cloud.height) == 1
        and int(cloud.point_step) == 26
        and int(cloud.row_step) == int(cloud.width) * int(cloud.point_step)
        and len(cloud.data) == expected_size
        and not bool(cloud.is_bigendian)
    )


def _validated_lidar_end(header_ns: int, first_ns: int, last_ns: int) -> int:
    if abs(first_ns - header_ns) > FIRST_POINT_STAMP_TOLERANCE_NS:
        raise ValueError("首点时间与 header 不一致")
    span_ns = last_ns - header_ns
    if not 0 < span_ns <= MAX_LIDAR_FRAME_SPAN_NS:
        raise ValueError("点云帧跨度不在 (0, 0.2] 秒内")
    return last_ns


def _custom_frame_end_ns(message, header_ns: int) -> int:
    if not message.points:
        raise ValueError("点云没有逐点时间")
    offsets = [int(point.offset_time) for point in message.points]
    if min(offsets) < 0:
        raise ValueError("逐点相对时间为负")
    return _validated_lidar_end(header_ns, header_ns + min(offsets), header_ns + max(offsets))


def _pointcloud_frame_end_ns(message, header_ns: int) -> int:
    if not _pointcloud_layout_valid(message) or int(message.width) == 0:
        raise ValueError("逐点时间字段布局无效或点云为空")
    times = np.ndarray(
        shape=(int(message.width),), dtype="<f8", buffer=message.data,
        offset=18, strides=(int(message.point_step),),
    )
    if not np.all(np.isfinite(times)):
        raise ValueError("逐点绝对时间包含非有限值")
    return _validated_lidar_end(header_ns, int(np.min(times)), int(np.max(times)))


def _count_summary(counts: Sequence[int]) -> str:
    if not counts:
        return "frames=0"
    return f"frames={len(counts)}, min={min(counts)}, max={max(counts)}"


def _read_xyz(cloud) -> np.ndarray:
    from sensor_msgs_py import point_cloud2

    # Mid360 PointCloud2 deliberately mixes float32 XYZ/intensity with uint8
    # tag/line and float64 per-point timestamp.  read_points_numpy() rejects
    # that mixed layout even when only XYZ are requested; read_points() first
    # and then select the three structured fields instead.
    points = point_cloud2.read_points(
        cloud, field_names=["x", "y", "z"], skip_nans=True
    )
    xyz = np.column_stack([points[name] for name in ("x", "y", "z")])
    xyz = np.asarray(xyz, dtype=float).reshape((-1, 3))
    xyz = xyz[np.all(np.isfinite(xyz), axis=1)]
    if xyz.shape[0] > 6000:
        stride = int(math.ceil(xyz.shape[0] / 6000))
        xyz = xyz[::stride]
    return xyz


def fit_inverted_floor(points: np.ndarray) -> Optional[Dict[str, float]]:
    """Fit the expected +Z, z~=0.52 m floor in the raw lidar frame."""
    points = np.asarray(points, dtype=float).reshape((-1, 3))
    finite = np.all(np.isfinite(points), axis=1)
    radius = np.linalg.norm(points[:, :2], axis=1)
    candidate = points[
        finite
        & (radius >= 0.5)
        & (radius <= 4.0)
        & (points[:, 2] >= 0.25)
        & (points[:, 2] <= 0.80)
    ]
    if candidate.shape[0] < 150:
        return None
    if candidate.shape[0] > 30000:
        stride = int(math.ceil(candidate.shape[0] / 30000))
        candidate = candidate[::stride]

    rng = np.random.default_rng(520)
    best_mask = None
    best_count = 0
    for _ in range(800):
        sample = candidate[rng.choice(candidate.shape[0], size=3, replace=False)]
        normal = np.cross(sample[1] - sample[0], sample[2] - sample[0])
        normal_norm = float(np.linalg.norm(normal))
        if normal_norm < 1e-9:
            continue
        normal /= normal_norm
        if normal[2] < 0.0:
            normal = -normal
        if normal[2] < math.cos(math.radians(15.0)):
            continue
        offset = -float(np.dot(normal, sample[0]))
        height = -offset / normal[2]
        if not 0.30 <= height <= 0.75:
            continue
        mask = np.abs(candidate @ normal + offset) <= 0.035
        count = int(np.count_nonzero(mask))
        if count > best_count:
            best_count = count
            best_mask = mask

    if best_mask is None or best_count < 150:
        return None

    inliers = candidate[best_mask]
    centroid = np.mean(inliers, axis=0)
    _, _, vh = np.linalg.svd(inliers - centroid, full_matrices=False)
    normal = vh[-1]
    if normal[2] < 0.0:
        normal = -normal
    offset = -float(np.dot(normal, centroid))
    distances = np.abs(candidate @ normal + offset)
    inliers = candidate[distances <= 0.035]
    if inliers.shape[0] < 150 or normal[2] <= 0.0:
        return None

    height = -offset / normal[2]
    tilt_deg = math.degrees(math.acos(float(np.clip(normal[2], -1.0, 1.0))))
    rms = float(np.sqrt(np.mean(np.square(inliers @ normal + offset))))
    return {
        "height_m": float(height),
        "tilt_deg": float(tilt_deg),
        "rms_m": rms,
        "inliers": float(inliers.shape[0]),
        "candidates": float(candidate.shape[0]),
        "x_span_m": float(np.ptp(inliers[:, 0])),
        "y_span_m": float(np.ptp(inliers[:, 1])),
    }


def stationary_imu_metrics(samples: Sequence[ImuSample]) -> Optional[Dict[str, float]]:
    if not samples:
        return None
    acceleration = np.asarray([sample.acceleration for sample in samples], dtype=float)
    angular_velocity = np.asarray(
        [sample.angular_velocity for sample in samples], dtype=float
    )
    if not np.all(np.isfinite(acceleration)) or not np.all(np.isfinite(angular_velocity)):
        return None
    mean_acceleration = np.mean(acceleration, axis=0)
    mean_norm = float(np.linalg.norm(mean_acceleration))
    if mean_norm < 1e-12:
        tilt_deg = math.inf
    else:
        tilt_deg = math.degrees(
            math.acos(float(np.clip(-mean_acceleration[2] / mean_norm, -1.0, 1.0)))
        )
    gyro_norm = np.linalg.norm(angular_velocity, axis=1)
    acceleration_norm = np.linalg.norm(acceleration, axis=1)
    return {
        "mean_ax": float(mean_acceleration[0]),
        "mean_ay": float(mean_acceleration[1]),
        "mean_az": float(mean_acceleration[2]),
        "mean_acc_norm": mean_norm,
        "acc_norm_std": float(np.std(acceleration_norm)),
        "tilt_deg": float(tilt_deg),
        "mean_gyro_norm": float(np.linalg.norm(np.mean(angular_velocity, axis=0))),
        "gyro_norm_p95": float(np.percentile(gyro_norm, 95)),
    }


def _deserialize(serialized, message_type):
    from rclpy.serialization import deserialize_message

    return deserialize_message(serialized, message_type)


def read_bag(path: Path) -> BagEvidence:
    try:
        import rosbag2_py
        from rosidl_runtime_py.utilities import get_message
    except ImportError as error:
        raise RuntimeError(
            "ROS 2 Python bag APIs are unavailable; source /opt/ros/humble and the current workspace"
        ) from error

    if not path.exists():
        raise RuntimeError(f"bag path does not exist: {path}")

    reader = rosbag2_py.SequentialReader()
    try:
        reader.open(
            rosbag2_py.StorageOptions(uri=str(path), storage_id=""),
            rosbag2_py.ConverterOptions(
                input_serialization_format="", output_serialization_format=""
            ),
        )
    except Exception as error:
        raise RuntimeError(f"cannot open bag {path}: {error}") from error

    evidence = BagEvidence()
    evidence.topic_types = {
        topic.name: topic.type for topic in reader.get_all_topics_and_types()
    }
    classes = {}
    for topic, expected_type in EXPECTED_TYPES.items():
        if evidence.topic_types.get(topic) == expected_type:
            try:
                classes[topic] = get_message(expected_type)
            except Exception as error:
                raise RuntimeError(
                    f"cannot load {expected_type}; source the workspace that recorded this bag"
                ) from error

    reader.set_filter(rosbag2_py.StorageFilter(topics=list(EXPECTED_TYPES)))
    while reader.has_next():
        topic, serialized, record_ns = reader.read_next()
        if topic not in evidence.streams:
            continue
        stream = evidence.streams[topic]
        stream.observe_record(record_ns)
        message_type = classes.get(topic)
        if message_type is None:
            continue

        if topic == "/livox/lidar":
            # Deserializing each CustomMsg is intentionally more expensive than
            # sampling: a timestamp regression in an unsampled frame must not
            # pass a pre-mapping safety gate.
            message = _deserialize(serialized, message_type)
            header_ns = _stamp_ns(message.header.stamp)
            stream.observe_header(header_ns, record_ns, message.header.frame_id)
            try:
                stream.lidar_end_ns.append(_custom_frame_end_ns(message, header_ns))
            except ValueError:
                stream.lidar_end_ns.append(None)
            if int(message.timebase) != header_ns or int(message.point_num) != len(message.points):
                evidence.custom_payload_errors += 1
            evidence.custom_point_counts.append(int(message.point_num))
            continue

        message = _deserialize(serialized, message_type)
        if topic == "/livox/lidar/pointcloud":
            stream.observe_header(
                _stamp_ns(message.header.stamp), record_ns, message.header.frame_id
            )
            try:
                stream.lidar_end_ns.append(
                    _pointcloud_frame_end_ns(message, _stamp_ns(message.header.stamp))
                )
            except ValueError:
                stream.lidar_end_ns.append(None)
            evidence.cloud_point_counts.append(int(message.width) * int(message.height))
            evidence.cloud_field_sets.append({item.name for item in message.fields})
            evidence.cloud_layout_valid.append(_pointcloud_layout_valid(message))
            if len(stream.record_ns) <= 3 or len(stream.record_ns) % 50 == 0:
                evidence.ground_chunks.append(_read_xyz(message))
        elif topic in ("/livox/imu", "/sensor/mid360/imu"):
            stamp_ns = _stamp_ns(message.header.stamp)
            stream.observe_header(stamp_ns, record_ns, message.header.frame_id)
            sample = ImuSample(
                stamp_ns=stamp_ns,
                acceleration=(
                    float(message.linear_acceleration.x),
                    float(message.linear_acceleration.y),
                    float(message.linear_acceleration.z),
                ),
                angular_velocity=(
                    float(message.angular_velocity.x),
                    float(message.angular_velocity.y),
                    float(message.angular_velocity.z),
                ),
            )
            if topic == "/livox/imu":
                evidence.raw_imu.append(sample)
            else:
                evidence.normalized_imu.append(sample)
        elif topic == "/sensor/mid360/health":
            stream.observe_header(
                _stamp_ns(message.header.stamp), record_ns, message.header.frame_id
            )
            evidence.health.append(
                (
                    record_ns,
                    bool(message.healthy),
                    bool(message.degraded),
                    message.sensor_name,
                    message.diagnostic,
                )
            )
        elif topic == "/tf_static":
            for transform in message.transforms:
                parent = _clean_frame(transform.header.frame_id)
                child = _clean_frame(transform.child_frame_id)
                translation = transform.transform.translation
                rotation = transform.transform.rotation
                evidence.transforms.setdefault((parent, child), []).append(
                    TransformSample(
                        translation=(translation.x, translation.y, translation.z),
                        rotation=(rotation.x, rotation.y, rotation.z, rotation.w),
                    )
                )

    return evidence


def _stream_duration_and_rate(stream: StreamEvidence) -> Tuple[float, float]:
    if len(stream.record_ns) < 2:
        return 0.0, 0.0
    duration = (stream.record_ns[-1] - stream.record_ns[0]) / 1e9
    rate = (len(stream.record_ns) - 1) / duration if duration > 0.0 else 0.0
    return duration, rate


def _check_headers(topic: str, stream: StreamEvidence) -> CheckResult:
    pairs = stream.header_record_ns
    if len(pairs) < 2:
        return CheckResult(f"{topic} headers", False, "fewer than two decoded headers")
    header_ns = np.asarray([item[0] for item in pairs], dtype=np.int64)
    record_ns = np.asarray([item[1] for item in pairs], dtype=np.int64)
    if np.any(header_ns <= 0):
        return CheckResult(f"{topic} headers", False, "zero or negative header stamp")
    if np.any(np.diff(header_ns) < 0):
        return CheckResult(f"{topic} headers", False, "header stamp moved backwards")
    if np.any(np.diff(header_ns) == 0):
        return CheckResult(f"{topic} headers", False, "duplicate header stamp")
    reference_ns = header_ns
    timing_detail = ""
    reference_name = "header"
    if topic in LIDAR_TOPICS:
        if len(stream.lidar_end_ns) != len(pairs) or any(
            stamp is None for stamp in stream.lidar_end_ns
        ):
            return CheckResult(f"{topic} headers", False, "逐点时间证据缺失或非法，不能验证帧末延迟")
        reference_ns = np.asarray(stream.lidar_end_ns, dtype=np.int64)
        spans_ns = reference_ns - header_ns
        if np.any(spans_ns <= 0) or np.any(spans_ns > MAX_LIDAR_FRAME_SPAN_NS):
            return CheckResult(f"{topic} headers", False, "点云帧跨度不在 (0, 0.2] 秒内")
        if np.any(np.diff(reference_ns) <= 0):
            return CheckResult(f"{topic} headers", False, "点云帧末时间未严格递增")
        reference_name = "frame_end"
        timing_detail = (
            f", 首点到录制中位={float(np.median(np.abs(record_ns-header_ns)))/1e9:.4f}s"
            f", 帧跨度中位={float(np.median(spans_ns))/1e9:.4f}s"
        )
    delays = np.abs(record_ns - reference_ns) / 1e9
    median_delay = float(np.median(delays))
    p99_delay = float(np.percentile(delays, 99))
    passed = (
        median_delay <= MAX_MEDIAN_HEADER_DELAY_S
        and p99_delay <= MAX_P99_HEADER_DELAY_S
    )
    return CheckResult(
        f"{topic} headers",
        passed,
        f"samples={len(pairs)}, median |record-{reference_name}|={median_delay:.4f}s, "
        f"p99={p99_delay:.4f}s{timing_detail}",
    )


def _check_lidar_stamp_alignment(evidence: BagEvidence) -> CheckResult:
    custom_stamps = {
        header_ns
        for header_ns, _ in evidence.streams["/livox/lidar"].header_record_ns
    }
    pointcloud_stamps = {
        header_ns
        for header_ns, _ in evidence.streams[
            "/livox/lidar/pointcloud"
        ].header_record_ns
    }
    matching = custom_stamps.intersection(pointcloud_stamps)
    denominator = max(len(custom_stamps), len(pointcloud_stamps))
    overlap = len(matching) / denominator if denominator else 0.0
    passed = min(len(custom_stamps), len(pointcloud_stamps)) >= 2 and overlap >= 0.80
    return CheckResult(
        "CustomMsg/PointCloud2 stamps",
        passed,
        f"matching stamps={len(matching)}/{denominator} ({100.0 * overlap:.1f}%); "
        f"CustomMsg={len(custom_stamps)}, PointCloud2={len(pointcloud_stamps)}",
    )


def _check_imu_copy(evidence: BagEvidence) -> CheckResult:
    raw = {sample.stamp_ns: sample for sample in evidence.raw_imu}
    normalized = {sample.stamp_ns: sample for sample in evidence.normalized_imu}
    common = sorted(set(raw).intersection(normalized))
    denominator = max(len(raw), len(normalized))
    overlap = len(common) / denominator if denominator else 0.0
    max_error = math.inf
    if common:
        errors = []
        for stamp in common:
            raw_values = raw[stamp].acceleration + raw[stamp].angular_velocity
            normalized_values = (
                normalized[stamp].acceleration + normalized[stamp].angular_velocity
            )
            errors.append(
                max(abs(left - right) for left, right in zip(raw_values, normalized_values))
            )
        max_error = max(errors)
    passed = overlap >= 0.80 and max_error <= 1e-12
    return CheckResult(
        "raw/normalized IMU copy",
        passed,
        f"matching stamps={len(common)}/{denominator} ({100.0 * overlap:.1f}%), max value delta={max_error:.3g}",
    )


def evaluate(evidence: BagEvidence) -> List[CheckResult]:
    results: List[CheckResult] = []

    for topic, expected_type in EXPECTED_TYPES.items():
        actual_type = evidence.topic_types.get(topic)
        results.append(
            CheckResult(
                f"{topic} type",
                actual_type == expected_type,
                f"actual={actual_type or 'missing'}, expected={expected_type}",
            )
        )

    for topic, (minimum_rate, maximum_rate) in RATE_LIMITS_HZ.items():
        stream = evidence.streams[topic]
        duration, rate = _stream_duration_and_rate(stream)
        passed = (
            duration >= MIN_STREAM_DURATION_S
            and minimum_rate <= rate <= maximum_rate
        )
        results.append(
            CheckResult(
                f"{topic} rate",
                passed,
                f"count={len(stream.record_ns)}, duration={duration:.2f}s, rate={rate:.2f}Hz, allowed=[{minimum_rate:.0f},{maximum_rate:.0f}]Hz",
            )
        )

    expected_frames = {
        "/livox/lidar": {"mid360_frame"},
        "/livox/lidar/pointcloud": {"mid360_frame"},
        "/livox/imu": {"livox_frame"},
        "/sensor/mid360/imu": {"mid360_imu_frame"},
    }
    for topic, expected in expected_frames.items():
        actual = evidence.streams[topic].frames
        results.append(
            CheckResult(
                f"{topic} frame",
                actual == expected,
                f"actual={sorted(actual)}, expected={sorted(expected)}",
            )
        )

    for topic in (
        "/livox/lidar",
        "/livox/lidar/pointcloud",
        "/livox/imu",
        "/sensor/mid360/imu",
        "/sensor/mid360/health",
    ):
        results.append(_check_headers(topic, evidence.streams[topic]))

    results.append(_check_lidar_stamp_alignment(evidence))
    results.append(
        CheckResult(
            "CustomMsg payload",
            bool(evidence.custom_point_counts)
            and min(evidence.custom_point_counts) >= 100
            and evidence.custom_payload_errors == 0,
            f"{_count_summary(evidence.custom_point_counts)}, "
            f"timebase/count mismatches={evidence.custom_payload_errors}",
        )
    )
    required_cloud_fields = {"x", "y", "z", "intensity", "tag", "line", "timestamp"}
    fields_ok = bool(evidence.cloud_field_sets) and all(
        required_cloud_fields.issubset(fields) for fields in evidence.cloud_field_sets
    )
    points_ok = bool(evidence.cloud_point_counts) and min(evidence.cloud_point_counts) >= 100
    layout_ok = bool(evidence.cloud_layout_valid) and all(evidence.cloud_layout_valid)
    results.append(
        CheckResult(
            "PointCloud2 payload",
            fields_ok and points_ok and layout_ok,
            f"{_count_summary(evidence.cloud_point_counts)}, required fields present={fields_ok}, "
            f"26-byte Livox layout={layout_ok}",
        )
    )

    results.append(_check_imu_copy(evidence))
    imu_metrics = stationary_imu_metrics(evidence.normalized_imu)
    if imu_metrics is None:
        results.append(CheckResult("stationary inverted IMU", False, "no finite IMU samples"))
    else:
        passed = (
            0.90 <= imu_metrics["mean_acc_norm"] <= 1.10
            and imu_metrics["acc_norm_std"] <= 0.05
            and imu_metrics["tilt_deg"] <= 10.0
            and imu_metrics["mean_gyro_norm"] <= 0.02
            and imu_metrics["gyro_norm_p95"] <= 0.05
        )
        results.append(
            CheckResult(
                "stationary inverted IMU",
                passed,
                "mean acc=[{mean_ax:+.4f},{mean_ay:+.4f},{mean_az:+.4f}]g, "
                "|mean|={mean_acc_norm:.4f}g, norm std={acc_norm_std:.4f}g, "
                "tilt from -Z={tilt_deg:.2f}deg, mean gyro norm={mean_gyro_norm:.4f}rad/s, "
                "gyro p95={gyro_norm_p95:.4f}rad/s".format(**imu_metrics),
            )
        )

    if not evidence.health:
        results.append(CheckResult("pipeline health", False, "no health messages"))
    else:
        first_record_ns = evidence.health[0][0]
        settled = [item for item in evidence.health if item[0] - first_record_ns >= 2_000_000_000]
        bad = [item for item in settled if not item[1] or item[2] or item[3] != "mid360"]
        final = evidence.health[-1]
        passed = bool(settled) and not bad and final[1] and not final[2]
        results.append(
            CheckResult(
                "pipeline health",
                passed,
                f"settled samples={len(settled)}, degraded={len(bad)}, final={final[1]}/{final[2]} ({final[4]})",
            )
        )

    for key, (expected_translation, expected_rotation) in EXPECTED_TFS.items():
        samples = evidence.transforms.get(key, [])
        matching = 0
        invalid = 0
        for sample in samples:
            try:
                rotation = _quaternion_matrix(sample.rotation)
                translation = np.asarray(sample.translation, dtype=float)
                if np.allclose(translation, expected_translation, atol=1e-5, rtol=0.0) and np.allclose(
                    rotation, expected_rotation, atol=1e-6, rtol=0.0
                ):
                    matching += 1
                else:
                    invalid += 1
            except ValueError:
                invalid += 1
        parents = sorted(
            parent for parent, child in evidence.transforms if child == key[1]
        )
        results.append(
            CheckResult(
                f"TF {key[0]} -> {key[1]}",
                matching > 0 and invalid == 0 and parents == [key[0]],
                f"matching={matching}, conflicting/invalid={invalid}, parents={parents}",
            )
        )

    nonempty_chunks = [chunk for chunk in evidence.ground_chunks if chunk.size]
    floor = fit_inverted_floor(np.vstack(nonempty_chunks)) if nonempty_chunks else None
    if floor is None:
        results.append(
            CheckResult(
                "raw cloud floor",
                False,
                "no broad +Z floor plane near the expected 0.520 m height",
            )
        )
    else:
        passed = (
            abs(floor["height_m"] - 0.520) <= MAX_FLOOR_HEIGHT_ERROR_M
            and floor["tilt_deg"] <= 5.0
            and floor["rms_m"] <= 0.035
            and floor["inliers"] >= 200
            and floor["x_span_m"] >= 1.0
            and floor["y_span_m"] >= 1.0
        )
        results.append(
            CheckResult(
                "raw cloud floor",
                passed,
                "height={height_m:.3f}m, tilt={tilt_deg:.2f}deg, rms={rms_m:.3f}m, "
                "inliers={inliers:.0f}/{candidates:.0f}, span={x_span_m:.2f}x{y_span_m:.2f}m".format(
                    **floor
                ),
            )
        )

    return results


def _print_report(results: Iterable[CheckResult]) -> bool:
    all_passed = True
    for result in results:
        status = "PASS" if result.passed else "FAIL"
        print(f"[{status}] {result.name}: {result.detail}")
        all_passed = all_passed and result.passed
    print()
    if all_passed:
        print(
            "PASS: stationary sensor bag meets the automated inverted_520 gate. "
            "Still verify horizontal axes, xy offset, and mechanical follow relationship on site."
        )
    else:
        print("FAIL: do not start Point-LIO, terrain, or mapping with this evidence.")
    return all_passed


def main(argv: Optional[Sequence[str]] = None) -> int:
    parser = argparse.ArgumentParser(
        description="Validate a stationary real Mid360 rosbag before mapping"
    )
    parser.add_argument("bag", type=Path, help="rosbag2 output directory")
    args = parser.parse_args(argv)
    try:
        evidence = read_bag(args.bag.expanduser().resolve())
        results = evaluate(evidence)
    except Exception as error:
        # This is an offline safety gate: malformed storage, CDR, PointCloud2,
        # or custom type support must fail closed with one actionable message,
        # rather than leaking a traceback and being mistaken for a partial pass.
        print(f"ERROR: {error}", file=sys.stderr)
        return 2
    return 0 if _print_report(results) else 1


if __name__ == "__main__":
    sys.exit(main())
