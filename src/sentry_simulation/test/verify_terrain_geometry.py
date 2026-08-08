#!/usr/bin/env python3
"""几何真值判据：在仿真里断言 terrain 点云的**姿态与位置**与世界真值一致。

与 `verify_height_gate` 的分工：那条只验 z 方向的标量（地面高度 p05、窗内点占比、
intensity 门），一个绕 x 轴的整体旋转仍可能让它通过 —— 只要还有足够的点落进
`[0, 2]` 这个很宽的窗。本条补上缺的那几个自由度：

    判据 1   地面拟合平面的法向  ->  roll / pitch                （期望 0°）
    判据 2   该平面在机器人处的高度  ->  落地平移                 （期望 0 m）
    判据 3a  至少两个地标箱在各自 SDF footprint 内  ->  地标位置
    判据 3b  障碍点落在已知箱/墙 footprint 内的比例  ->  yaw 与 xy 尺度  （期望 1.00）
    判据 4   已知空旷环带内的障碍点数  ->  伪障碍（倾斜会把地面误判成障碍）

判据 1+2 覆盖 loam_interface 坐标前缀的两种典型错法，且**诊断互不混淆**（实测 A/B
见 README）：

    lidar_frame 与 base_frame 同取（前缀退化为单位变换）
        -> 判据 2 红（地面沉到 −0.4915），判据 1/3/4 全绿。
           纯 z 平移不改变 terrain 的"离地高度"语义，所以障碍照样认得出来——
           这正是它当初能骗过所有存在性检查的原因。
    lidar_frame 误用带 roll −58.0645° 的 mid360_imu_frame
        -> 判据 1/2/3a/3b/4 全红。地面拟合出 27.3° 倾斜（不是 58°：terrain 会重新
           估计局部地面，倾斜下只剩一个畸变子集，拟合残差 rms 也从 0.020 涨到
           0.297），障碍点纯度掉到 0.145，机器人脚边冒出 70 个伪障碍。

这不是 pytest 用例，而是需要仿真+定位+terrain 链已在运行的**运行时**检查脚本
（放在 test/ 下是为了跟随包一起安装）。用法见 `verify_height_gate` 的同名章节，
或直接：

    ros2 launch sentry_simulation simulation_bringup.launch.py    # 终端 1
    ros2 run sentry_simulation verify_terrain_geometry            # 终端 2

退出码 0 表示全部判据通过，非 0 表示有判据失败并打印原因。
"""

import math
import sys
import time

import numpy as np
import rclpy
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2
from sentry_simulation.ground_truth_guard import GroundTruthGuard

# ---------------------------------------------------------------------------
# 世界真值。全部抄自 worlds/height_gate_test.sdf，单位 m，世界坐标系。
# (cx, cy) 是箱子中心的水平位置，(hx, hy) 是水平半长。
# ---------------------------------------------------------------------------
OBSTACLES_IN_WORLD = (
    # name,            cx,    cy,   hx,   hy,   箱高
    ("obstacle_low", 2.0, 1.6, 0.20, 0.20, 0.30),
    ("obstacle_mid", 0.0, 2.0, 0.20, 0.20, 0.90),
    ("obstacle_tall", -2.5, 0.0, 0.15, 1.50, 1.80),
)

# room_walls 的四个 link 也是合法障碍。出生点距墙 8 m，terrain_map 的 clearingDis=6 m
# 时看不到；车辆沿 +x 移动后东墙进入局部点云，必须纳入纯度分母的已知几何。
ROOM_WALLS_IN_WORLD = (
    # name,         cx,   cy,   hx,   hy
    ("wall_pos_x", 8.0, 0.0, 0.10, 8.00),
    ("wall_neg_x", -8.0, 0.0, 0.10, 8.00),
    ("wall_pos_y", 0.0, 8.0, 8.00, 0.10),
    ("wall_neg_y", 0.0, -8.0, 8.00, 0.10),
)

# ---------------------------------------------------------------------------
# 点的分类阈值。terrain_analysis 把 intensity 换成"离地高度"
# （terrain_analysis/src/terrainAnalysis.cpp:566），所以 intensity 就是分类依据。
# ---------------------------------------------------------------------------
GROUND_INTENSITY_MAX = 0.05  # 离地 5 cm 以内算地面
OBSTACLE_INTENSITY_MIN = 0.15  # 高于 costmap 的 0.1 门限，留出地面噪声余量

# 地面平面只用机器人周围这个半径内的点拟合：更远处点稀疏且掠射，拟合噪声大。
GROUND_FIT_RADIUS = 4.0
MIN_GROUND_POINTS = 100

# ---------------------------------------------------------------------------
# 判据阈值。全部按 height_gate_test 世界的实测分布定，实测值见 README 的基线表。
# ---------------------------------------------------------------------------
# 判据 1：地面法向与 z 轴的夹角。期望 0°，6 次实测 0.010 ~ 0.082°。要抓的错误
# （误用带 roll −58.0645° 的 mid360_imu_frame 当 lidar_frame）是 58°，量级差三个
# 数量级。取 1.5°（≈ 实测最大值的 18 倍）：既不会被拟合噪声触发，又能抓住比 58°
# 小得多的外参写错。
MAX_GROUND_TILT_DEG = 1.5

# 判据 2：地面平面在机器人正下方的高度。期望 0，实测 +0.003 ~ +0.006。要抓的错误
# （前缀取单位变换）是 −0.497。取 0.08（≈ 实测最大值的 13 倍、错误量级的 1/6）。
MAX_GROUND_OFFSET = 0.08

# 判据 3a：障碍 footprint 外扩量与每箱最少点数。外扩量要容纳 terrain 的体素化
# （scanVoxelSize 0.05）、Point-LIO 初始化残差、以及点落在箱子表面而非中心。
# 每箱点数实测 low 15~29 / mid 18~22 / tall 32~38，取 8（最差项的一半）——点数多
# 少受扫描图样影响大，不适合卡紧，真正的位置灵敏度交给下面的纯度判据。
FOOTPRINT_MARGIN = 0.25
MIN_POINTS_PER_OBSTACLE = 8
# terrain_map 是局部衰减图，车辆移动后远处箱子可能离开视野或被遮挡。两个可见的、
# 空间分离的地标已足以让 3b 对 xy/yaw 错位保持约束，不能再要求三个箱子永远同时可见。
MIN_VISIBLE_LANDMARKS = 2

# 判据 3b：落在某个 footprint 内的障碍点占全部障碍点的比例。这是本脚本最锐利的
# 一条：所有局部障碍都应落在 SDF 已知箱体或墙体内，出生点 6 次实测**全部是 1.00**（73/73、
# 68/68、88/88、74/74、84/84、89/89），一个游离点都没有。整体 yaw 偏转、xy 尺度
# 错误、或地面被误判成障碍，都会立刻把它拉下来。取 0.85。
MIN_FOOTPRINT_PURITY = 0.85

# 判据 4：机器人周围这个环带里没有任何实体（最近的箱面在 1.8 m 处），落在里面的
# 障碍点只可能是把地面误判成了障碍。内径避开车体自身。实测 6 次全是 0。
# 这一条在数学上是 3b 的子集，但它的诊断直接指向"MPPI 会以为自己被围住"这个
# 操作后果，所以单列。
FREE_ANNULUS_INNER = 0.6
FREE_ANNULUS_OUTER = 1.5
MAX_POINTS_IN_FREE_ANNULUS = 5

# 采样：先等第一帧，再继续收 SETTLE_S 秒，取点数最多的一帧。terrain_map 有
# decayTime 0.5 的累积，第一帧往往比稳态稀疏。
TIMEOUT_S = 40.0
SETTLE_S = 5.0


def _read_xyzi(msg: PointCloud2) -> np.ndarray:
    offsets = {field.name: field.offset for field in msg.fields}
    for required in ("x", "y", "z", "intensity"):
        if required not in offsets:
            raise RuntimeError(f"cloud lacks `{required}`: {[f.name for f in msg.fields]}")
    dtype = np.dtype(
        {
            "names": ["x", "y", "z", "intensity"],
            "formats": ["<f4"] * 4,
            "offsets": [offsets["x"], offsets["y"], offsets["z"], offsets["intensity"]],
            "itemsize": msg.point_step,
        }
    )
    array = np.frombuffer(msg.data, dtype=dtype)
    finite = (
        np.isfinite(array["x"])
        & np.isfinite(array["y"])
        & np.isfinite(array["z"])
        & np.isfinite(array["intensity"])
    )
    return array[finite]


def _yaw_from_odometry(msg: Odometry) -> float:
    q = msg.pose.pose.orientation
    return math.atan2(
        2.0 * (q.w * q.z + q.x * q.y),
        1.0 - 2.0 * (q.y * q.y + q.z * q.z),
    )


def _derive_odom_from_world(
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


def _transform_xy(
    x: np.ndarray | float,
    y: np.ndarray | float,
    transform: tuple[float, float, float],
) -> tuple[np.ndarray | float, np.ndarray | float]:
    """应用二维 T_target_source=(yaw, tx, ty)。"""
    yaw, tx, ty = transform
    cos_yaw, sin_yaw = math.cos(yaw), math.sin(yaw)
    return cos_yaw * x - sin_yaw * y + tx, sin_yaw * x + cos_yaw * y + ty


def _invert_transform(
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


def _inside_footprint(
    x: np.ndarray,
    y: np.ndarray,
    cx: float,
    cy: float,
    hx: float,
    hy: float,
) -> np.ndarray:
    return (np.abs(x - cx) <= hx + FOOTPRINT_MARGIN) & (
        np.abs(y - cy) <= hy + FOOTPRINT_MARGIN
    )


def _collect() -> dict:
    """收一帧 terrain 点云（取 SETTLE_S 窗口内点数最多的一帧）。"""
    rclpy.init()
    node = rclpy.create_node("verify_terrain_geometry")
    best: dict = {}
    latest: dict = {}
    guard = GroundTruthGuard(node)

    def on_ground_truth(msg: Odometry) -> None:
        # 真值参与解 T_odom_world。陈旧快照会让整个换算基于一个过期位姿，
        # 于是所有 footprint 判据都在错的坐标系里比 —— 而且不报错。
        guard.observe(msg)
        latest["ground_truth"] = msg

    def on_odom(msg: Odometry) -> None:
        latest["odom"] = msg

    def on_terrain(msg: PointCloud2) -> None:
        data = _read_xyzi(msg)
        if data.size == 0 or "ground_truth" not in latest or "odom" not in latest:
            return
        if "data" not in best or data.size > best["data"].size:
            best["data"] = data
            best["frame"] = msg.header.frame_id
            # terrain_map、真值 odom 与定位 odom 均持续发布。脚本用于静止或停车后检查，
            # 因此在选中点云帧时快照最新两套位姿即可避免 spawn 点硬编码。
            best["ground_truth"] = latest["ground_truth"]
            best["odom"] = latest["odom"]

    node.create_subscription(PointCloud2, "/terrain_map", on_terrain, qos_profile_sensor_data)
    node.create_subscription(
        Odometry, "/sim/odometry_gt", on_ground_truth, qos_profile_sensor_data
    )
    node.create_subscription(Odometry, "/odom", on_odom, qos_profile_sensor_data)

    deadline = time.time() + TIMEOUT_S
    while "data" not in best and time.time() < deadline:
        rclpy.spin_once(node, timeout_sec=0.5)

    if "data" in best:
        settle_deadline = time.time() + SETTLE_S
        while time.time() < settle_deadline:
            rclpy.spin_once(node, timeout_sec=0.5)

    # 在销毁节点前取判定结果：守卫要用 node 的时钟。
    best["gt_ok"], best["gt_why"] = guard.check()
    best["gt_status"] = guard.describe()

    node.destroy_node()
    rclpy.shutdown()
    return best


def _fit_ground_plane(xyz: np.ndarray) -> tuple:
    """最小二乘拟合 z = a*x + b*y + c，返回 (a, b, c)。"""
    design = np.column_stack([xyz[:, 0], xyz[:, 1], np.ones(xyz.shape[0])])
    coeffs, *_ = np.linalg.lstsq(design, xyz[:, 2], rcond=None)
    return float(coeffs[0]), float(coeffs[1]), float(coeffs[2])


def main() -> int:
    sample = _collect()
    if "data" not in sample:
        print(f"FAIL: {TIMEOUT_S:.0f}s 内没收到 /terrain_map 上的有效点云")
        return 2

    data = sample["data"]
    x = data["x"].astype(np.float64)
    y = data["y"].astype(np.float64)
    z = data["z"].astype(np.float64)
    intensity = data["intensity"].astype(np.float64)

    ground_truth = sample["ground_truth"]
    odom = sample["odom"]
    robot_in_world = (
        ground_truth.pose.pose.position.x,
        ground_truth.pose.pose.position.y,
        _yaw_from_odometry(ground_truth),
    )
    robot_in_odom = (
        odom.pose.pose.position.x,
        odom.pose.pose.position.y,
        _yaw_from_odometry(odom),
    )
    odom_from_world = _derive_odom_from_world(robot_in_world, robot_in_odom)
    # footprint 真值定义在 world；把 terrain 点从 odom 逆变换回 world 后再分类。
    world_from_odom = _invert_transform(odom_from_world)
    world_x, world_y = _transform_xy(x, y, world_from_odom)

    robot_x, robot_y, _ = robot_in_odom
    radius_from_robot = np.hypot(x - robot_x, y - robot_y)

    print(f"frame                = {sample['frame']}")
    print(f"points               = {x.size}")
    print(f"robot xy in world    = ({robot_in_world[0]:+.3f}, {robot_in_world[1]:+.3f})")
    print(f"robot xy in odom     = ({robot_x:+.3f}, {robot_y:+.3f})")
    print(
        "T_odom_world         = "
        f"yaw {math.degrees(odom_from_world[0]):+.3f} deg, "
        f"t=({odom_from_world[1]:+.3f}, {odom_from_world[2]:+.3f})"
    )
    print()

    failures = []

    # ------------------------------------------------------------------ 判据 0
    # 真值参与解 T_odom_world（上面那行打印的换算）。陈旧快照会让**整个换算**基于一个
    # 过期位姿，于是下面所有 footprint 判据都在错的坐标系里比较 —— 而且不报错。
    print(f"ground truth         = {sample.get('gt_status', '未知')}")
    if not sample.get("gt_ok", False):
        failures.append(sample.get("gt_why", "真值新鲜度未知"))

    # ---------------------------------------------------------------- 判据 1/2
    is_ground = (intensity < GROUND_INTENSITY_MAX) & (radius_from_robot < GROUND_FIT_RADIUS)
    ground_count = int(is_ground.sum())
    print(f"ground points        = {ground_count}  (intensity < {GROUND_INTENSITY_MAX}, r < {GROUND_FIT_RADIUS})")

    if ground_count < MIN_GROUND_POINTS:
        failures.append(
            f"地面点只有 {ground_count} 个，不足 {MIN_GROUND_POINTS}，无法拟合平面"
            f"（基线约 1000 个）。terrain 链可能没在出点；也可能点云整体倾斜，"
            f"使 terrain_analysis 把绝大多数点判成障碍——本次障碍点 "
            f"{int((intensity >= OBSTACLE_INTENSITY_MIN).sum())} 个，基线约 80 个。"
        )
    else:
        a, b, c = _fit_ground_plane(np.column_stack([x[is_ground], y[is_ground], z[is_ground]]))
        tilt_deg = float(np.degrees(np.arctan(np.hypot(a, b))))
        z_at_robot = a * robot_x + b * robot_y + c
        residual = z[is_ground] - (a * x[is_ground] + b * y[is_ground] + c)
        print(f"  plane z = {a:+.5f}*x {b:+.5f}*y {c:+.5f}")
        print(f"  tilt from vertical = {tilt_deg:.3f} deg   (max {MAX_GROUND_TILT_DEG})")
        print(f"  z at robot         = {z_at_robot:+.4f} m    (max |{MAX_GROUND_OFFSET}|)")
        print(f"  fit residual rms   = {float(np.sqrt((residual ** 2).mean())):.4f} m")

        # 判据 1：地面必须是水平的。倾斜说明 loam_interface 的坐标前缀带了姿态
        # （典型：误用带 roll −58.0645° 的 mid360_imu_frame 当 lidar_frame）。
        if tilt_deg > MAX_GROUND_TILT_DEG:
            failures.append(
                f"地面拟合平面偏离水平 {tilt_deg:.2f}°，超出 {MAX_GROUND_TILT_DEG}°。"
                " loam_interface 的坐标前缀可能带了姿态分量"
                "（应为纯平移 mid360_imu_ground_frame <- mid360_imu_level_frame）。"
            )

        # 判据 2：地面必须落在机器人脚下的 0 附近。整体下沉说明落地平移没生效。
        if abs(z_at_robot) > MAX_GROUND_OFFSET:
            failures.append(
                f"地面在机器人处的高度是 {z_at_robot:+.3f} m，超出 ±{MAX_GROUND_OFFSET}。"
                " loam_interface 的落地平移可能未生效（odom 原点仍在 IMU 高度 0.49690）。"
            )

    # ---------------------------------------------------------------- 判据 3a/3b
    print()
    is_obstacle = intensity >= OBSTACLE_INTENSITY_MIN
    obstacle_count = int(is_obstacle.sum())
    print(f"obstacle points      = {obstacle_count}  (intensity >= {OBSTACLE_INTENSITY_MIN})")

    inside_any = np.zeros_like(is_obstacle)
    visible_landmarks = 0
    for name, cx, cy, hx, hy, height in OBSTACLES_IN_WORLD:
        inside = is_obstacle & _inside_footprint(world_x, world_y, cx, cy, hx, hy)
        inside_any |= inside
        count = int(inside.sum())
        if count >= MIN_POINTS_PER_OBSTACLE:
            visible_landmarks += 1
        print(
            f"  {name:<14} h={height:.2f}  footprint@world ({cx:+.3f}, {cy:+.3f}) "
            f"±({hx + FOOTPRINT_MARGIN:.2f}, {hy + FOOTPRINT_MARGIN:.2f})  "
            f"points = {count}  (min {MIN_POINTS_PER_OBSTACLE})"
        )
    for _, cx, cy, hx, hy in ROOM_WALLS_IN_WORLD:
        inside_any |= is_obstacle & _inside_footprint(
            world_x, world_y, cx, cy, hx, hy
        )

    print(
        f"  visible landmarks = {visible_landmarks} / {len(OBSTACLES_IN_WORLD)}"
        f"  (min {MIN_VISIBLE_LANDMARKS})"
    )
    # 判据 3a：局部图里至少要有两个已知地标箱。归零通常意味着它们被高度门整体
    # 滤掉；车辆移动后，远处地标自然离开衰减窗口，不应因此误报。
    if visible_landmarks < MIN_VISIBLE_LANDMARKS:
        failures.append(
            f"只有 {visible_landmarks} 个地标箱达到 {MIN_POINTS_PER_OBSTACLE} 点，"
            f"不足 {MIN_VISIBLE_LANDMARKS} 个。可见箱子可能被高度门滤掉，"
            "或点云整体位置偏离了世界真值。"
        )

    purity = int(inside_any.sum()) / obstacle_count if obstacle_count else 0.0
    print(
        f"  footprint purity   = {int(inside_any.sum())} / {obstacle_count} = {purity:.3f}"
        f"  (min {MIN_FOOTPRINT_PURITY})"
    )

    # 判据 3b：每个障碍点都必须落在某个已知箱体或房间墙 footprint 里。整体 yaw
    # 偏转、xy 尺度错误都会先在这里露出来——它比 3a 灵敏，
    # 因为 obstacle_tall 的 footprint 在 y 向有 ±1.75 m，单看点数对 yaw 不敏感。
    if obstacle_count and purity < MIN_FOOTPRINT_PURITY:
        failures.append(
            f"只有 {100 * purity:.1f}% 的障碍点落在三个已知 footprint 内，"
            f"低于 {100 * MIN_FOOTPRINT_PURITY:.0f}%。点云整体位姿与世界真值不符"
            "（yaw 偏转 / xy 尺度错误），或地面被误判成了障碍。"
        )

    # ------------------------------------------------------------------ 判据 4
    print()
    in_annulus = (
        is_obstacle
        & (radius_from_robot >= FREE_ANNULUS_INNER)
        & (radius_from_robot <= FREE_ANNULUS_OUTER)
    )
    annulus_count = int(in_annulus.sum())
    print(
        f"free annulus r∈[{FREE_ANNULUS_INNER}, {FREE_ANNULUS_OUTER}] "
        f"obstacle points = {annulus_count}  (max {MAX_POINTS_IN_FREE_ANNULUS})"
    )

    # 判据 4：机器人周围一圈是空地板，出现障碍点说明地面被误判。倾斜的点云会让
    # terrain_analysis 在同一个体素里看到很大的 z 跨度，从而把地面算成障碍。
    if annulus_count > MAX_POINTS_IN_FREE_ANNULUS:
        failures.append(
            f"机器人周围 [{FREE_ANNULUS_INNER}, {FREE_ANNULUS_OUTER}] m 的空地板上出现了 "
            f"{annulus_count} 个障碍点，超出 {MAX_POINTS_IN_FREE_ANNULUS}。"
            " terrain_analysis 把地面误判成了障碍，通常源于点云整体倾斜。"
        )

    if failures:
        print()
        for item in failures:
            print(f"FAIL: {item}")
        return 1

    print()
    print("PASS: terrain 点云的姿态与位置与世界真值一致。")
    return 0


if __name__ == "__main__":
    sys.exit(main())
