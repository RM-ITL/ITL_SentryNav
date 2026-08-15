"""由 IMU link 的后求解运动反算理想比力。

输入速度必须是 IMU link 原点的速度，而不是底盘原点速度。这样云台运动产生的
alpha×r + omega×(omega×r) 已经包含在速度变化里，不会被遗漏。
"""

import math
from typing import Iterable

Vector3 = tuple[float, float, float]
Quaternion = tuple[float, float, float, float]  # x, y, z, w


def _finite(values: Iterable[float]) -> bool:
    return all(math.isfinite(value) for value in values)


def normalize_quaternion(q: Quaternion) -> Quaternion:
    """返回单位四元数；非有限或退化输入抛 ValueError。"""
    if not _finite(q):
        raise ValueError("四元数含非有限值")
    norm = math.sqrt(sum(value * value for value in q))
    if norm < 1e-12:
        raise ValueError("四元数模长退化")
    return tuple(value / norm for value in q)


def rotate_vector(q: Quaternion, vector: Vector3) -> Vector3:
    """用 q 把向量从局部系旋到父系。"""
    qx, qy, qz, qw = normalize_quaternion(q)
    vx, vy, vz = vector
    # v' = v + 2*w*(q_xyz x v) + 2*q_xyz x (q_xyz x v)
    tx = 2.0 * (qy * vz - qz * vy)
    ty = 2.0 * (qz * vx - qx * vz)
    tz = 2.0 * (qx * vy - qy * vx)
    return (
        vx + qw * tx + (qy * tz - qz * ty),
        vy + qw * ty + (qz * tx - qx * tz),
        vz + qw * tz + (qx * ty - qy * tx),
    )


def inverse_rotate_vector(q: Quaternion, vector: Vector3) -> Vector3:
    """用 q 的逆把向量从父系旋回局部系。"""
    qx, qy, qz, qw = normalize_quaternion(q)
    return rotate_vector((-qx, -qy, -qz, qw), vector)


def specific_force_from_link_samples(
    previous_stamp_s: float,
    previous_orientation: Quaternion,
    previous_linear_velocity_link: Vector3,
    current_stamp_s: float,
    current_orientation: Quaternion,
    current_linear_velocity_link: Vector3,
    gravity_world: Vector3 = (0.0, 0.0, -9.81),
) -> Vector3:
    """由两帧 link 位姿/速度反算当前 IMU 系的平均比力。

    orientation 是 link 到世界的旋转，速度按 ROS Odometry 契约在 link 系表达。
    先把两帧速度各自旋到世界系做有限差分，再计算 f = R^T(a - g)。
    """
    values = (
        previous_stamp_s,
        current_stamp_s,
        *previous_linear_velocity_link,
        *current_linear_velocity_link,
        *gravity_world,
    )
    if not _finite(values):
        raise ValueError("时间、速度或重力含非有限值")
    dt = current_stamp_s - previous_stamp_s
    if dt <= 0.0:
        raise ValueError(f"真值时间必须严格递增，实际 dt={dt}")

    previous_velocity_world = rotate_vector(
        previous_orientation, previous_linear_velocity_link
    )
    current_velocity_world = rotate_vector(
        current_orientation, current_linear_velocity_link
    )
    acceleration_world = tuple(
        (current_velocity_world[i] - previous_velocity_world[i]) / dt
        for i in range(3)
    )
    force_world = tuple(acceleration_world[i] - gravity_world[i] for i in range(3))
    return inverse_rotate_vector(current_orientation, force_world)
