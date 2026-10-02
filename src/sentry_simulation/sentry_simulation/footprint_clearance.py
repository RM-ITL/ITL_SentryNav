"""仿真车体包络与世界障碍之间的最小间隙（纯函数，不依赖 ROS）。

为什么不用"车心到障碍中心距离"：那是点对点度量，对箱体侧面、箱角与长墙都不对应真实
接触。以 obstacle_mid（0.4×0.4）和本模型外包（0.44×0.36）为例，开始接触时的车心距
从迎面 0.38、侧擦 0.42 到擦角 0.566 不等，任何单一阈值都必然漏掉一类擦碰；长墙
obstacle_tall 按中心点算更是无意义。

本模块的度量：真值位姿下车体外包矩形（随真值 yaw 旋转）到障碍水平截面矩形的最小距离，
重叠时为 0。几何常量取自生成的仿真 SDF 与世界 SDF，由
test/test_footprint_clearance.py 逐项钉住；它们描述**仿真模型**，不是实车 520×500。

采样修正：真值以离散样本给出，两样本之间的接触可能被漏看。对相邻样本，按"直线插值 +
匀速转角"把中间任一时刻的包络位移上界取为 Δd/2 + R·|Δψ|/2（R 为外包外接半径），而
包络到障碍的间隙对刚体位移是 1-Lipschitz 的，因此每段的保守下界为
min(两端间隙) − 该上界。所有段取最小即"插值轨迹的间隙下界"。
它只约束首末真值样本之间的这条插值轨迹，不能证明真实物理轨迹全程无接触；仅限制采样
间隔并不能排除样本之间的往返或加速度。样本间隔由调用方另行限制（见 max_sample_gap_s）。
"""

import math

# 仿真模型车体外包（base_footprint 系，真值 /sim/odometry_gt 的 robot_base_frame 与之
# 共原点）：底盘碰撞箱 0.42×0.30，四轮圆柱 r=0.06、L=0.04 位于 (±0.16, ±0.16) 且轴沿 y，
# 故 x 半长 max(0.21, 0.16+0.06)=0.22，y 半宽 max(0.15, 0.16+0.02)=0.18；
# big_yaw 碰撞箱 0.18×0.18 绕 z 旋转时外接半径 0.127，落在外包之内。
# 外包是矩形近似，比真实轮廓略大（保守）。
ROBOT_HALF_X = 0.22
ROBOT_HALF_Y = 0.18
ROBOT_CIRCUMRADIUS = math.hypot(ROBOT_HALF_X, ROBOT_HALF_Y)

# worlds/height_gate_test.sdf 中全部静态碰撞箱的水平截面（世界系，均无 yaw）：
# 名称 -> (中心 x, 中心 y, 半长 x, 半宽 y)。地面不参与。
WORLD_BOXES = {
    "obstacle_low": (2.0, 1.6, 0.2, 0.2),
    "obstacle_mid": (0.0, 2.0, 0.2, 0.2),
    "obstacle_tall": (-2.5, 0.0, 0.15, 1.5),
    "wall_north": (8.0, 0.0, 0.1, 8.0),
    "wall_south": (-8.0, 0.0, 0.1, 8.0),
    "wall_east": (0.0, 8.0, 8.0, 0.1),
    "wall_west": (0.0, -8.0, 8.0, 0.1),
}

# 50 Hz 真值的相邻样本间隔上限。超过它说明真值有缺口，插值假设与漏检上界都不再可信。
MAX_SAMPLE_GAP_S = 0.2


def _robot_corners(x: float, y: float, yaw: float) -> list:
    c, s = math.cos(yaw), math.sin(yaw)
    return [
        (x + c * dx - s * dy, y + s * dx + c * dy)
        for dx, dy in (
            (ROBOT_HALF_X, ROBOT_HALF_Y),
            (-ROBOT_HALF_X, ROBOT_HALF_Y),
            (-ROBOT_HALF_X, -ROBOT_HALF_Y),
            (ROBOT_HALF_X, -ROBOT_HALF_Y),
        )
    ]


def _box_corners(box: tuple) -> list:
    cx, cy, hx, hy = box
    return [(cx + hx, cy + hy), (cx - hx, cy + hy), (cx - hx, cy - hy), (cx + hx, cy - hy)]


def _overlap(a: list, b: list) -> bool:
    """分离轴定理：两凸四边形在所有边法向上的投影都相交才算重叠（接触计为重叠）。"""
    for polygon in (a, b):
        for i in range(4):
            x0, y0 = polygon[i]
            x1, y1 = polygon[(i + 1) % 4]
            nx, ny = y1 - y0, x0 - x1
            pa = [nx * px + ny * py for px, py in a]
            pb = [nx * px + ny * py for px, py in b]
            if max(pa) < min(pb) or max(pb) < min(pa):
                return False
    return True


def _point_segment(p: tuple, a: tuple, b: tuple) -> float:
    ax, ay = a
    dx, dy = b[0] - ax, b[1] - ay
    length2 = dx * dx + dy * dy
    t = 0.0 if length2 == 0.0 else max(0.0, min(1.0, ((p[0] - ax) * dx + (p[1] - ay) * dy) / length2))
    return math.hypot(p[0] - (ax + t * dx), p[1] - (ay + t * dy))


def footprint_gap(x: float, y: float, yaw: float, box: tuple) -> float:
    """车体外包在 (x, y, yaw) 时到一个世界箱体的最小间隙；重叠或接触为 0。"""
    robot = _robot_corners(x, y, yaw)
    obstacle = _box_corners(box)
    if _overlap(robot, obstacle):
        return 0.0
    # 不相交的两凸多边形，最近点对必有一端是顶点。
    best = float("inf")
    for points, edges in ((robot, obstacle), (obstacle, robot)):
        for p in points:
            for i in range(4):
                best = min(best, _point_segment(p, edges[i], edges[(i + 1) % 4]))
    return best


def _wrapped(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


def min_clearance(poses: list, boxes: dict = WORLD_BOXES) -> tuple:
    """返回 (采样最近箱体名, 采样最小间隙, 插值轨迹的间隙下界)。

    poses 为按时间排序的 (x, y, yaw) 真值样本。没有样本时返回 (None, None, None)，
    调用方必须把它当作"无法判定"，不能当作通过。
    """
    if not poses:
        return None, None, None
    gaps = {name: [footprint_gap(x, y, yaw, box) for x, y, yaw in poses]
            for name, box in boxes.items()}
    worst_name, worst_sampled = min(
        ((name, min(values)) for name, values in gaps.items()), key=lambda item: item[1])
    interpolated = worst_sampled if len(poses) == 1 else float("inf")
    for (x0, y0, yaw0), (x1, y1, yaw1), index in zip(poses, poses[1:], range(len(poses) - 1)):
        drift = 0.5 * math.hypot(x1 - x0, y1 - y0) + 0.5 * ROBOT_CIRCUMRADIUS * abs(_wrapped(yaw1 - yaw0))
        for values in gaps.values():
            interpolated = min(interpolated, min(values[index], values[index + 1]) - drift)
    return worst_name, worst_sampled, interpolated


def max_sample_gap_s(stamps_s: list) -> float:
    """测量戳必须有限且严格递增；不足两条或非法时间序列一律返回 inf。

    重复缓存的到达可以很密，但并未提供新的真值测量，不能把 0 间隔当作完整覆盖。
    """
    if len(stamps_s) < 2 or not all(math.isfinite(t) for t in stamps_s):
        return float("inf")
    gaps = [b - a for a, b in zip(stamps_s, stamps_s[1:])]
    if any(gap <= 0.0 for gap in gaps):
        return float("inf")
    return max(gaps)
