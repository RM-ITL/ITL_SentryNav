import math

import pytest

from sentry_simulation.sim_chassis_executor import (
    clock_moved_backwards,
    is_fresh_age,
    limit_planar_velocity,
    rotate_big_yaw_to_chassis,
)


@pytest.mark.parametrize(
    "yaw,vx,vy,expected_x,expected_y",
    [
        (0.0, 1.0, 2.0, 1.0, 2.0),
        (math.pi / 2.0, 1.0, 0.0, 0.0, 1.0),
        (-math.pi / 2.0, 1.0, 0.0, 0.0, -1.0),
        (math.pi / 6.0, 1.0, 0.0, math.sqrt(3.0) / 2.0, 0.5),
    ],
)
def test_big_yaw_to_chassis_rotation(yaw, vx, vy, expected_x, expected_y):
    actual_x, actual_y = rotate_big_yaw_to_chassis(vx, vy, yaw)
    assert actual_x == pytest.approx(expected_x)
    assert actual_y == pytest.approx(expected_y)


def test_freshness_rejects_future_and_invalid_ages():
    assert is_fresh_age(0.0, 0.5)
    assert is_fresh_age(0.5, 0.5)
    assert not is_fresh_age(0.5001, 0.5)
    assert not is_fresh_age(-0.001, 0.5)
    assert not is_fresh_age(float("nan"), 0.5)
    assert not is_fresh_age(float("inf"), 0.5)


def test_clock_rewind_detection_ignores_first_and_forward_samples():
    assert not clock_moved_backwards(100, None)
    assert not clock_moved_backwards(100, 100)
    assert not clock_moved_backwards(101, 100)
    assert clock_moved_backwards(99, 100)


def test_rate_limit_applies_to_normal_commands_per_axis():
    limited = limit_planar_velocity(
        previous=(1.0, -1.0),
        target=(0.0, 0.0),
        max_accel=1.0,
        period_s=0.02,
    )
    assert limited == pytest.approx((0.98, -0.98))


def test_emergency_stop_bypasses_rate_limit():
    limited = limit_planar_velocity(
        previous=(1.0, -1.0),
        target=(0.0, 0.0),
        max_accel=1.0,
        period_s=0.02,
        emergency_stop=True,
    )
    assert limited == (0.0, 0.0)
