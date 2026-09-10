"""IMU link 真值到理想比力的纯数学测试。"""

import math

import pytest

from sentry_simulation.imu_consistency import (
    inverse_rotate_vector,
    rotate_vector,
    specific_force_from_link_samples,
)


def _roll_quaternion(angle: float) -> tuple[float, float, float, float]:
    return (math.sin(0.5 * angle), 0.0, 0.0, math.cos(0.5 * angle))


def _yaw_quaternion(angle: float) -> tuple[float, float, float, float]:
    return (0.0, 0.0, math.sin(0.5 * angle), math.cos(0.5 * angle))


def test_rotation_round_trip():
    q = (0.2, -0.3, 0.1, 0.9)
    vector = (1.2, -3.4, 5.6)
    restored = inverse_rotate_vector(q, rotate_vector(q, vector))
    assert restored == pytest.approx(vector, abs=1e-12)


def test_static_tilted_imu_reports_gravity_in_its_own_axes():
    roll = -1.013416985
    q = _roll_quaternion(roll)
    force = specific_force_from_link_samples(
        1.0, q, (0.0, 0.0, 0.0), 1.005, q, (0.0, 0.0, 0.0)
    )
    assert force == pytest.approx(
        (0.0, 9.81 * math.sin(roll), 9.81 * math.cos(roll)), abs=1e-9
    )


def test_linear_acceleration_is_added_to_specific_force():
    identity = (0.0, 0.0, 0.0, 1.0)
    force = specific_force_from_link_samples(
        0.0,
        identity,
        (0.0, 0.0, 0.0),
        0.01,
        identity,
        (0.02, -0.01, 0.0),
    )
    assert force == pytest.approx((2.0, -1.0, 9.81), abs=1e-12)


def test_imu_link_velocity_contains_centripetal_term():
    radius = 0.2
    omega = 3.0
    dt = 1e-4
    half_angle = omega * dt * 0.5

    q0 = _yaw_quaternion(-half_angle)
    q1 = _yaw_quaternion(half_angle)
    # IMU link 绕世界 z 轴、半径 radius 做匀速圆周运动。输入是 link 原点速度，
    # 因而差分必须恢复 omega x (omega x r)，不需要判据另读底盘原点。
    v0_world = (
        radius * omega * math.sin(half_angle),
        radius * omega * math.cos(half_angle),
        0.0,
    )
    v1_world = (
        -radius * omega * math.sin(half_angle),
        radius * omega * math.cos(half_angle),
        0.0,
    )
    v0_link = inverse_rotate_vector(q0, v0_world)
    v1_link = inverse_rotate_vector(q1, v1_world)
    force = specific_force_from_link_samples(0.0, q0, v0_link, dt, q1, v1_link)

    assert math.hypot(force[0], force[1]) == pytest.approx(
        radius * omega * omega, rel=1e-8
    )
    assert force[2] == pytest.approx(9.81, abs=1e-12)


def test_imu_link_velocity_contains_tangential_alpha_cross_r_term():
    radius = 0.2
    alpha = 4.0
    dt = 1e-4
    half_t = 0.5 * dt
    angle = 0.5 * alpha * half_t * half_t
    q0 = _yaw_quaternion(angle)
    q1 = _yaw_quaternion(angle)
    omega0 = -alpha * half_t
    omega1 = alpha * half_t
    radial_world = rotate_vector(q1, (radius, 0.0, 0.0))
    v0_world = (-omega0 * radial_world[1], omega0 * radial_world[0], 0.0)
    v1_world = (-omega1 * radial_world[1], omega1 * radial_world[0], 0.0)
    force = specific_force_from_link_samples(
        0.0,
        q0,
        inverse_rotate_vector(q0, v0_world),
        dt,
        q1,
        inverse_rotate_vector(q1, v1_world),
    )

    assert force[0] == pytest.approx(0.0, abs=1e-10)
    assert force[1] == pytest.approx(alpha * radius, rel=1e-10)
    assert force[2] == pytest.approx(9.81, abs=1e-12)


@pytest.mark.parametrize(
    "previous_stamp,current_stamp",
    [(1.0, 1.0), (2.0, 1.0), (float("nan"), 1.0)],
)
def test_invalid_time_is_rejected(previous_stamp, current_stamp):
    identity = (0.0, 0.0, 0.0, 1.0)
    with pytest.raises(ValueError):
        specific_force_from_link_samples(
            previous_stamp,
            identity,
            (0.0, 0.0, 0.0),
            current_stamp,
            identity,
            (0.0, 0.0, 0.0),
        )


def test_degenerate_orientation_is_rejected():
    with pytest.raises(ValueError):
        specific_force_from_link_samples(
            0.0,
            (0.0, 0.0, 0.0, 0.0),
            (0.0, 0.0, 0.0),
            0.01,
            (0.0, 0.0, 0.0, 1.0),
            (0.0, 0.0, 0.0),
        )
