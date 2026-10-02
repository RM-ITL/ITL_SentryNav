"""点云/真值时间对齐扫描的纯数学回归。"""

import pytest
import math

from sentry_simulation.timestamp_alignment import (
    has_material_nonzero_time_shift,
    scan_fixed_baseline_time_shift,
    interpolate_xy,
)


def _truth_position(stamp_s: float) -> tuple[float, float]:
    """1 秒后开始的非匀速二维轨迹，避免比例与时移完全等价。"""
    elapsed = max(0.0, stamp_s - 1.0)
    return 0.6 * elapsed + 0.15 * elapsed * elapsed, 0.08 * elapsed * elapsed


def _samples(period_s: float, start_s: float, end_s: float, position_at) -> list[tuple[int, float, float]]:
    count = round((end_s - start_s) / period_s)
    samples = []
    for index in range(count + 1):
        stamp_s = start_s + index * period_s
        x, y = position_at(stamp_s)
        samples.append((round(stamp_s * 1_000_000_000), x, y))
    return samples


def test_scan_recovers_known_header_time_shift_from_relative_motion():
    ground_truth = _samples(0.01, 0.0, 4.0, _truth_position)
    # 估计消息的 header 比其所代表的真值早 50 ms，所以应与 gt(t_est + 0.05) 对齐。
    estimate = _samples(0.1, 0.0, 3.8, lambda stamp_s: _truth_position(stamp_s + 0.05))
    scan = scan_fixed_baseline_time_shift(
        ground_truth,
        estimate,
        baseline_start_ns=0,
        baseline_end_ns=1_000_000_000,
        window_start_ns=1_000_000_000,
        window_end_ns=3_600_000_000,
        candidate_shifts_s=[step / 1000.0 for step in range(-100, 101, 5)],
    )

    assert scan is not None
    assert scan.best_fixed.shift_s == pytest.approx(0.05)
    assert scan.best_fixed.fixed_rms_m < 1e-12
    assert scan.zero_shift.fixed_rms_m > 0.03
    assert has_material_nonzero_time_shift(
        scan, max_abs_shift_s=0.025, min_rms_reduction_ratio=0.5
    )


def test_fixed_baseline_removes_static_frame_offset_without_creating_time_shift():
    ground_truth = _samples(0.01, 0.0, 4.0, _truth_position)
    estimate = _samples(
        0.1,
        0.0,
        3.8,
        lambda stamp_s: (
            _truth_position(stamp_s)[0] + 3.0,
            _truth_position(stamp_s)[1] - 1.5,
        ),
    )
    scan = scan_fixed_baseline_time_shift(
        ground_truth,
        estimate,
        baseline_start_ns=0,
        baseline_end_ns=1_000_000_000,
        window_start_ns=1_000_000_000,
        window_end_ns=3_600_000_000,
        candidate_shifts_s=[step / 1000.0 for step in range(-50, 51, 5)],
    )

    assert scan is not None
    assert scan.best_fixed.shift_s == pytest.approx(0.0)
    assert scan.best_fixed.fixed_rms_m < 1e-12
    assert not has_material_nonzero_time_shift(
        scan, max_abs_shift_s=0.025, min_rms_reduction_ratio=0.5
    )


def test_scan_requires_a_real_static_baseline_and_motion_window():
    samples = _samples(0.1, 1.0, 2.0, _truth_position)
    assert scan_fixed_baseline_time_shift(
        samples,
        samples,
        baseline_start_ns=0,
        baseline_end_ns=1_000_000_000,
        window_start_ns=1_000_000_000,
        window_end_ns=2_000_000_000,
        candidate_shifts_s=[0.0],
    ) is None


@pytest.mark.parametrize('frozen', ['both', 'estimate', 'truth'])
def test_stationary_or_frozen_stream_cannot_pass_time_alignment(frozen):
    moving = _samples(.1, 0., 4., _truth_position)
    still = _samples(.1, 0., 4., lambda _: (0., 0.))
    assert scan_fixed_baseline_time_shift(
        still if frozen in ('both', 'truth') else moving,
        still if frozen in ('both', 'estimate') else moving,
        baseline_start_ns=0, baseline_end_ns=1_000_000_000,
        window_start_ns=1_000_000_000, window_end_ns=4_000_000_000,
        candidate_shifts_s=[-.05, 0., .05]) is None


@pytest.mark.parametrize('bad', ['duplicate', 'backwards', 'nan'])
def test_measurement_corruption_is_rejected_without_sorting(bad):
    gt = _samples(.1, 0., 4., _truth_position)
    estimate = list(gt)
    if bad == 'duplicate': estimate[15] = estimate[14]
    elif bad == 'backwards': estimate[14], estimate[15] = estimate[15], estimate[14]
    else: estimate[15] = (estimate[15][0], float('nan'), 0.)
    with pytest.raises(ValueError):
        scan_fixed_baseline_time_shift(gt, estimate, baseline_start_ns=0,
            baseline_end_ns=1_000_000_000, window_start_ns=1_000_000_000,
            window_end_ns=4_000_000_000, candidate_shifts_s=[0.])


def test_known_pre_motion_frame_rotation_preserves_time_shift_detection():
    gt=_samples(.01,0.,4.,_truth_position)
    estimate=_samples(.1,0.,3.8,lambda t:(-_truth_position(t+.05)[1]+3.,_truth_position(t+.05)[0]-2.))
    scan=scan_fixed_baseline_time_shift(gt,estimate,baseline_start_ns=0,
        baseline_end_ns=1_000_000_000,window_start_ns=1_000_000_000,
        window_end_ns=3_600_000_000,candidate_shifts_s=[0.,.05],estimate_yaw_offset_rad=-math.pi/2)
    assert scan.best_fixed.shift_s==pytest.approx(.05)
    assert scan.best_fixed.fixed_rms_m<1e-12


def test_truth_gap_is_not_interpolated_but_sparse_estimates_are_valid():
    assert interpolate_xy([(0,0.,0.),(1_000_000_000,1.,0.)],500_000_000) is None
    gt=_samples(.01,0.,5.,_truth_position)
    estimate=_samples(.3,0.,4.8,_truth_position)
    scan=scan_fixed_baseline_time_shift(gt,estimate,baseline_start_ns=0,
        baseline_end_ns=1_000_000_000,window_start_ns=1_000_000_000,
        window_end_ns=4_800_000_000,candidate_shifts_s=[0.])
    assert scan is not None and scan.zero_shift.fixed_rms_m<1e-12
