"""odom 系与 Gazebo 世界系之间的二维刚体变换工具。

为什么需要它：Point-LIO 的世界系（camera_init ≡ odom）原点在 IMU 初始位置、
姿态由初始重力对齐解算——**yaw 不可观**。雷达正装（legacy，roll-only 安装）时
非退化重力对齐的最小旋转恰好保持航向，LIO 世界系碰巧与车体/世界对齐；雷达
倒置（当前 preset 为 inverted_520）时 body 系实测重力与配置重力**完全反平行**，对齐解退化成
一个单参数族（绕任何与重力正交的轴转 π 都成立，彼此相差绕重力轴的旋转），
实现固定选择了 Rx(π) 这个 gauge，与安装外参里的 yaw 分量（-π/2）组合后
**得到**约 90° 的常量偏角（实测 +90.0°）。

⚠ 推导边界（2026-08-28 复核修正）：这个 90° **不是数学必然**——若初始化
选择 Rz(-π/2)Rx(π) 这个 gauge，LIO 世界系就会与车体对齐。但重力无法区分
这两个 gauge，实现也没有任何机制保证对齐；因此下游**不应假设 odom ≡ world**
（legacy 的对齐只是 roll-only 安装的巧合，而非保证）。凡是"世界系里设计的几何"
（障碍位置、目标点）要发进 Nav2（map/odom 系），必须先乘 T_odom←world。

变换由同一刚体的两套位姿（Gazebo 真值 /sim/odometry_gt 与 LIO /odom）求出，
与 verify_terrain_geometry 的动态换算同式（2026-08-28 起为共享实现）。

有效性边界：yaw 分量 = fake_yaw_base 在 odom 中的 yaw − 底盘在世界中的 yaw，
其中 fake_yaw_base 的 yaw 被 pose_adapter 锁定在首帧。该式仅当**底盘自
pose_adapter 启动以来没有旋转**时等于真正的 frame 旋转（/cmd_spin 小陀螺会
破坏它）。绕障/几何判据都在不旋转底盘的场景下运行，满足此前提。
"""

import math


def yaw_from_quaternion(
    x: float, y: float, z: float, w: float
) -> float:
    """四元数 -> 绕 z 的 yaw（无 roll/pitch 时的标准式）。"""
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def derive_odom_from_world(
    robot_in_world: tuple[float, float, float],
    robot_in_odom: tuple[float, float, float],
) -> tuple[float, float, float]:
    """由同一刚体的两套位姿求 T_odom_world=(yaw, tx, ty)。"""
    world_x, world_y, world_yaw = robot_in_world
    odom_x, odom_y, odom_yaw = robot_in_odom
    yaw = odom_yaw - world_yaw
    cos_yaw, sin_yaw = math.cos(yaw), math.sin(yaw)
    tx = odom_x - (cos_yaw * world_x - sin_yaw * world_y)
    ty = odom_y - (sin_yaw * world_x + cos_yaw * world_y)
    return yaw, tx, ty


def transform_xy(
    x: float,
    y: float,
    transform: tuple[float, float, float],
) -> tuple[float, float]:
    """应用二维 T_target_source=(yaw, tx, ty)。"""
    yaw, tx, ty = transform
    cos_yaw, sin_yaw = math.cos(yaw), math.sin(yaw)
    return cos_yaw * x - sin_yaw * y + tx, sin_yaw * x + cos_yaw * y + ty


def invert_transform(
    transform: tuple[float, float, float],
) -> tuple[float, float, float]:
    yaw, tx, ty = transform
    inverse_yaw = -yaw
    cos_yaw, sin_yaw = math.cos(inverse_yaw), math.sin(inverse_yaw)
    return (
        inverse_yaw,
        -(cos_yaw * tx - sin_yaw * ty),
        -(sin_yaw * tx + cos_yaw * ty),
    )
