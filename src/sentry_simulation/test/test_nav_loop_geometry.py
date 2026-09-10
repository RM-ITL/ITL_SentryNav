"""导航判据不能把 map/odom 轨迹与 Gazebo 世界坐标的障碍直接比较。"""
import importlib.util
from pathlib import Path

import pytest

spec = importlib.util.spec_from_file_location('nav_loop', Path(__file__).with_name('verify_nav_loop.py'))
module = importlib.util.module_from_spec(spec)
spec.loader.exec_module(module)


def test_world_collision_is_detected_with_rotated_odom_axes():
    verifier = object.__new__(module.NavLoopVerifier)
    verifier._poses = [(-2.0, 0.0)]
    verifier._ground_truth_poses = [(0.0, 2.0)]
    name, distance = verifier.min_obstacle_clearance()
    assert name == 'obstacle_mid'
    assert distance == pytest.approx(0.0)


def test_odom_coordinate_overlap_is_not_a_world_collision():
    verifier = object.__new__(module.NavLoopVerifier)
    verifier._poses = [(0.0, 2.0)]
    verifier._ground_truth_poses = [(2.0, 0.0)]
    name, distance = verifier.min_obstacle_clearance()
    assert name == 'obstacle_low'
    assert distance == pytest.approx(1.6)
