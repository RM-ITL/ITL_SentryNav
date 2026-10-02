"""导航判据不能把 map/odom 轨迹与 Gazebo 世界坐标的障碍直接比较，且接触按车体包络判定。"""
import importlib.util
import math
from pathlib import Path
from types import SimpleNamespace

import pytest

spec = importlib.util.spec_from_file_location('nav_loop', Path(__file__).with_name('verify_nav_loop.py'))
module = importlib.util.module_from_spec(spec)
spec.loader.exec_module(module)


def _verifier(odom_poses, ground_truth_poses, stamps=None):
    verifier = object.__new__(module.NavLoopVerifier)
    verifier._poses = odom_poses
    verifier._ground_truth_poses = ground_truth_poses
    verifier._ground_truth_stamps = stamps if stamps is not None else [
        0.02 * i for i in range(len(ground_truth_poses))]
    return verifier


def test_world_collision_is_detected_with_rotated_odom_axes():
    verifier = _verifier([(-2.0, 0.0)], [(0.0, 2.0, 0.0)])
    name, sampled, certified = verifier.min_obstacle_clearance()
    assert name == 'obstacle_mid'
    assert sampled == 0.0 and certified == 0.0


def test_odom_coordinate_overlap_is_not_a_world_collision():
    # 车心距 obstacle_low 中心 1.6 m；外包边到箱边 1.6 - 0.18 - 0.2 = 1.22 m。
    verifier = _verifier([(0.0, 2.0)], [(2.0, 0.0, 0.0)])
    name, sampled, certified = verifier.min_obstacle_clearance()
    assert name == 'obstacle_low'
    assert sampled == pytest.approx(1.22)
    assert certified == sampled


def test_missing_ground_truth_is_not_a_clearance_pass():
    verifier = _verifier([(0.0, 0.0)], [])
    assert verifier.min_obstacle_clearance() == (None, None, None)
    ok, why = verifier.ground_truth_coverage()
    assert not ok and '0 条' in why


def test_ground_truth_gap_or_rewind_invalidates_the_trajectory():
    poses = [(0.1 * i, 0.0, 0.0) for i in range(4)]
    assert _verifier([], poses, [0.0, 0.02, 0.04, 0.06]).ground_truth_coverage() == (True, '')
    ok, why = _verifier([], poses, [0.0, 0.02, 0.5, 0.52]).ground_truth_coverage()
    assert not ok and '最大间隔' in why
    ok, why = _verifier([], poses, [0.0, 0.04, 0.02, 0.06]).ground_truth_coverage()
    assert not ok and '回退' in why


def test_motion_window_keeps_only_the_last_static_sample():
    verifier = _verifier([], [(0.0, 0.0, 0.0), (0.0, 0.0, 0.0), (0.0, 0.0, 0.1)], [1.0, 9.0, 10.0])
    verifier.begin_motion_window()
    assert verifier._ground_truth_poses == [(0.0, 0.0, 0.1)]
    assert verifier._ground_truth_stamps == [10.0]


def test_repeated_cached_ground_truth_does_not_cover_motion():
    verifier = _verifier([(0.0, 0.0), (3.0, 0.0)], [(0.0, 0.0, 0.0)] * 3, [1.0] * 3)
    ok, _ = verifier.ground_truth_coverage()
    assert not ok


def test_spin_coverage_uses_measurement_time_even_when_callbacks_arrive_in_a_burst():
    spin_spec = importlib.util.spec_from_file_location(
        'spin_nav', Path(__file__).with_name('verify_spin_nav.py'))
    spin_module = importlib.util.module_from_spec(spin_spec)
    spin_spec.loader.exec_module(spin_module)
    verifier = object.__new__(spin_module.SpinNavVerifier)
    arrival_ns = iter([10_000_000_000, 10_020_000_000])
    clock = SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=next(arrival_ns)))
    verifier._node = SimpleNamespace(get_clock=lambda: clock)
    verifier._gt_guard = SimpleNamespace(observe=lambda msg: None)
    verifier._gt_samples = []
    verifier._last_gt_yaw = None
    verifier._gt_yaw_accum = 0.0
    for nanosec in [0, 600_000_000]:
        msg = spin_module.Odometry()
        msg.header.stamp.sec = 1
        msg.header.stamp.nanosec = nanosec
        msg.pose.pose.orientation.w = 1.0
        verifier._on_ground_truth(msg)
    times = [sample[0] for sample in verifier.gt_samples]
    assert spin_module.footprint_clearance.max_sample_gap_s(times) == pytest.approx(0.6)


def test_spin_footprint_keeps_the_initial_world_heading():
    spin_spec = importlib.util.spec_from_file_location(
        'spin_nav', Path(__file__).with_name('verify_spin_nav.py'))
    spin_module = importlib.util.module_from_spec(spin_spec)
    spin_spec.loader.exec_module(spin_module)
    verifier = object.__new__(spin_module.SpinNavVerifier)
    verifier._gt_guard = SimpleNamespace(observe=lambda msg: None)
    verifier._gt_samples = []
    verifier._last_gt_yaw = None
    verifier._gt_yaw_accum = 0.0
    msg = spin_module.Odometry()
    msg.header.stamp.sec = 1
    msg.pose.pose.position.y = 1.58
    msg.pose.pose.orientation.z = math.sin(math.pi / 4)
    msg.pose.pose.orientation.w = math.cos(math.pi / 4)
    verifier._on_ground_truth(msg)
    _, x, y, yaw = verifier.gt_samples[0]
    # 90° 朝向时长边已经接触 obstacle_mid；错误地以相对 0° 画外包会留下 4 cm 假间隙。
    gap = spin_module.footprint_clearance.footprint_gap(
        x, y, yaw, spin_module.footprint_clearance.WORLD_BOXES['obstacle_mid'])
    assert gap == pytest.approx(0.0, abs=1e-12)
