"""仿真点云与定位轨迹时间对齐的纯数学工具。

这里的比较始终先从命令前的静止窗口解一次平移基线，之后不再为每个候选时移重拟合。
否则常量 frame 偏移、末端对齐或比例误差都会伪装成“时间已经同步”。
"""

from __future__ import annotations

from dataclasses import dataclass
import bisect
import math
import statistics
from typing import Iterable, Sequence


StampedXY = tuple[int, float, float]


@dataclass(frozen=True)
class TimeShiftCandidate:
    """固定基线下某个真值时移的残差与仅诊断用比例拟合结果。"""

    shift_s: float
    paired: int
    fixed_rms_m: float
    scale: float
    scaled_rms_m: float


@dataclass(frozen=True)
class TimeShiftScan:
    """候选扫描结果；决策应使用 best_fixed，而不是比例拟合项。"""

    zero_shift: TimeShiftCandidate
    best_fixed: TimeShiftCandidate
    best_scaled: TimeShiftCandidate


def rms_reduction_ratio(scan: TimeShiftScan) -> float:
    """最佳固定基线残差相对零时移的下降比例。"""
    zero_rms = scan.zero_shift.fixed_rms_m
    best_rms = scan.best_fixed.fixed_rms_m
    if not all(math.isfinite(value) for value in (zero_rms, best_rms)):
        raise ValueError("时间扫描残差必须有限")
    if zero_rms <= 1e-12:
        return 0.0
    return (zero_rms - best_rms) / zero_rms


def has_material_nonzero_time_shift(
    scan: TimeShiftScan,
    *,
    max_abs_shift_s: float,
    min_rms_reduction_ratio: float,
) -> bool:
    """判定非零最优点是否解释了足够多的残差，避免平坦 argmin 被误报为延迟。"""
    if max_abs_shift_s < 0.0 or not math.isfinite(max_abs_shift_s):
        raise ValueError("max_abs_shift_s 必须是有限非负数")
    if not 0.0 <= min_rms_reduction_ratio <= 1.0:
        raise ValueError("min_rms_reduction_ratio 必须落在 [0, 1]")
    return (
        abs(scan.best_fixed.shift_s) > max_abs_shift_s
        and rms_reduction_ratio(scan) >= min_rms_reduction_ratio
    )


def interpolate_xy(samples: Sequence[StampedXY], target_ns: int) -> tuple[float, float] | None:
    """在按 header.stamp 升序的真值轨迹上插值；区间外不外推。"""
    if not samples:
        return None
    stamps = [sample[0] for sample in samples]
    index = bisect.bisect_left(stamps, target_ns)
    if index < len(samples) and samples[index][0] == target_ns:
        return samples[index][1], samples[index][2]
    if index == 0 or index == len(samples):
        return None
    before = samples[index - 1]
    after = samples[index]
    span_ns = after[0] - before[0]
    if span_ns <= 0 or span_ns > 250_000_000:
        return None
    fraction = (target_ns - before[0]) / span_ns
    return (
        before[1] + fraction * (after[1] - before[1]),
        before[2] + fraction * (after[2] - before[2]),
    )


def _median_xy(samples: Iterable[StampedXY]) -> tuple[float, float]:
    values = list(samples)
    if not values:
        raise ValueError("基线窗口没有位姿样本")
    return (
        statistics.median(sample[1] for sample in values),
        statistics.median(sample[2] for sample in values),
    )


def _validate_samples(samples: Iterable[StampedXY], name: str) -> list[StampedXY]:
    validated = list(samples)
    for stamp_ns, x, y in validated:
        if type(stamp_ns) is not int or stamp_ns < 0 or not all(math.isfinite(value) for value in (x, y)):
            raise ValueError(f"{name} 含无效时间戳或非有限坐标")
    if any(b[0] <= a[0] for a, b in zip(validated, validated[1:])):
        raise ValueError(f"{name} 测量戳必须严格递增，不能排序掩盖回退或重复")
    return validated


def scan_fixed_baseline_time_shift(
    ground_truth: Iterable[StampedXY],
    estimate: Iterable[StampedXY],
    *,
    baseline_start_ns: int,
    baseline_end_ns: int,
    window_start_ns: int,
    window_end_ns: int,
    candidate_shifts_s: Iterable[float],
    minimum_pairs: int = 8,
    minimum_motion_m: float = 0.10,
    estimate_yaw_offset_rad: float = 0.0,
) -> TimeShiftScan | None:
    """扫描真值相对估计 header 的时移，返回固定基线下的最优候选。

    正 shift 表示用 ``gt(t_est + shift)`` 与估计比较。候选比例仅用于诊断，不能代替
    固定基线的 RMS，因为比例拟合会掩盖部分时间误差。
    """
    if baseline_end_ns <= baseline_start_ns or window_end_ns < window_start_ns:
        raise ValueError("时间窗口必须严格递增")
    if minimum_pairs < 2:
        raise ValueError("minimum_pairs 必须至少为 2")
    if not math.isfinite(minimum_motion_m) or minimum_motion_m <= 0:
        raise ValueError("minimum_motion_m 必须为有限正数")

    gt = _validate_samples(ground_truth, "真值")
    est = _validate_samples(estimate, "估计")
    if not math.isfinite(estimate_yaw_offset_rad):
        raise ValueError('基线坐标旋转必须有限')
    c, s = math.cos(estimate_yaw_offset_rad), math.sin(estimate_yaw_offset_rad)
    est = [(stamp, c*x-s*y, s*x+c*y) for stamp,x,y in est]
    gt_baseline = [
        sample for sample in gt if baseline_start_ns <= sample[0] < baseline_end_ns
    ]
    est_baseline = [
        sample for sample in est if baseline_start_ns <= sample[0] < baseline_end_ns
    ]
    est_window = [
        sample for sample in est if window_start_ns <= sample[0] <= window_end_ns
    ]
    if (
        len(gt_baseline) < 3
        or len(est_baseline) < 3
        or len(est_window) < minimum_pairs
    ):
        return None

    gt_base_x, gt_base_y = _median_xy(gt_baseline)
    est_base_x, est_base_y = _median_xy(est_baseline)
    # A stationary or frozen trajectory cannot identify a time shift, even with zero RMS.
    gt_window = [p for p in gt if window_start_ns <= p[0] <= window_end_ns]
    for window, bx, by in ((gt_window, gt_base_x, gt_base_y), (est_window, est_base_x, est_base_y)):
        if max((math.hypot(x-bx, y-by) for _, x, y in window), default=0.) < minimum_motion_m:
            return None
        # Estimate samples need not be dense: compare each measured stamp independently.
        # Ground-truth interpolation itself rejects spans over 0.25 s below.
    candidates: list[TimeShiftCandidate] = []
    for shift_s in candidate_shifts_s:
        if not math.isfinite(shift_s):
            raise ValueError("候选时移必须有限")
        shift_ns = round(shift_s * 1_000_000_000)
        pairs: list[tuple[float, float, float, float]] = []
        for stamp_ns, est_x, est_y in est_window:
            truth = interpolate_xy(gt, stamp_ns + shift_ns)
            if truth is None:
                continue
            pairs.append((
                est_x - est_base_x,
                est_y - est_base_y,
                truth[0] - gt_base_x,
                truth[1] - gt_base_y,
            ))
        if len(pairs) < minimum_pairs:
            continue

        fixed_squared = [
            (est_x - gt_x) ** 2 + (est_y - gt_y) ** 2
            for est_x, est_y, gt_x, gt_y in pairs
        ]
        denominator = math.fsum(gt_x * gt_x + gt_y * gt_y for _, _, gt_x, gt_y in pairs)
        scale = (
            math.fsum(est_x * gt_x + est_y * gt_y for est_x, est_y, gt_x, gt_y in pairs)
            / denominator
            if denominator > 1e-12
            else float("nan")
        )
        scaled_squared = [
            (est_x - scale * gt_x) ** 2 + (est_y - scale * gt_y) ** 2
            for est_x, est_y, gt_x, gt_y in pairs
        ]
        candidates.append(
            TimeShiftCandidate(
                shift_s=shift_s,
                paired=len(pairs),
                fixed_rms_m=math.sqrt(math.fsum(fixed_squared) / len(fixed_squared)),
                scale=scale,
                scaled_rms_m=math.sqrt(math.fsum(scaled_squared) / len(scaled_squared)),
            )
        )

    if not candidates:
        return None
    return TimeShiftScan(
        zero_shift=min(candidates, key=lambda item: abs(item.shift_s)),
        best_fixed=min(candidates, key=lambda item: item.fixed_rms_m),
        best_scaled=min(candidates, key=lambda item: item.scaled_rms_m),
    )
