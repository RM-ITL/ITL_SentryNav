#!/usr/bin/env python3
# pyright: reportMissingImports=false, reportAttributeAccessIssue=false, reportOptionalMemberAccess=false

"""绕障判据：目标点**正后方挡着一个障碍**，车必须绕过去而不是撞上去。

为什么单独写一条：`verify_nav_loop` 走的是无障碍直线，它的 clearance 判据（最近障碍
1.8 m vs 阈值 0.3）在那条路线上**不可能失败**，所以它证明的是"闭环成立与能到点"，
不证明绕障。文档里把这一点列为"最容易被读错的结论"之一。

这条判据 2026-08-08 才可能做：此前底盘用 MecanumDrive，13 组探针实验证明它结构上做不到
横移，车只能沿固定朝向直进直退，要求绕行的目标会让 MPPI 持续规划执行不了的运动。换成
VelocityControl 后横移可用，绕障才有意义。

几何（世界系，全部由 worlds/height_gate_test.sdf 推出，无人工标定值）：

    起点 ≈ (0, -0.15)          障碍 obstacle_mid (0, 2.0)，0.4×0.4×0.9
    目标   (0, 4.0)            —— 起点到目标的直线正穿障碍中心

    车 robot_radius 0.25，障碍半宽 0.2 => 几何上至少要横向让开 0.45 m。

四条判据缺一不可，每条都对应一种"看起来成功其实没绕"的假通过：

  1. 到达目标            —— 撞停在障碍前会失败
  2. 横向绕行量下限      —— 直穿过去（障碍没进 costmap）会失败
  3. 全程净空下限        —— 贴着障碍蹭过去会失败
  4. 路程超过直线一定量  —— 与 2 互补：捕捉"直线走 + 终点凑巧偏了"的情形

判据 2 是核心：没有它，"车到了目标"可以由"障碍根本没被看见、车直接开过去"满足
（Ignition 里车会撞停，但若障碍恰好被高度门滤掉、又恰好碰撞体没挡住，就会假通过）。

**goal 的坐标系（2026-08-28 修）**：障碍与目标的世界坐标由 SDF 设计，但 NavigateToPose
只接受 map/odom 系坐标。LIO 世界系的 yaw 不可观：正装（legacy）碰巧与车体对齐
（roll-only 安装下非退化对齐的最小旋转恰保持航向），倒置（当前为 inverted_520）时重力
反平行、对齐 gauge 退化为单参数族，当前 Rx(π) 选择与安装外参组合后差约 90°
（非数学必然，但无对齐保证）。因此本判据在发 goal 前用 /sim/odometry_gt 与
/odom 的同刻位姿对求 T_odom←world，把世界系目标换算到 odom 系再下发
（与 verify_terrain_geometry 的动态换算同式，共享实现见
sentry_simulation/odom_world_transform.py）。适用前提：底盘自 pose_adapter
启动后未旋转（本判据不转底盘，成立）。

用法（需要 simulation_bringup 已在运行、车在出生点、Nav2 lifecycle active）：
    ros2 run sentry_simulation verify_obstacle_avoidance
"""

import math
import sys
import time

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry, Path
from rclpy.action import ActionClient
from rclpy.qos import qos_profile_sensor_data
from sentry_simulation.ground_truth_guard import GroundTruthGuard
from sentry_simulation.odom_world_transform import (
    derive_odom_from_world,
    transform_xy,
    yaw_from_quaternion,
)

GOAL_X = 0.0
GOAL_Y = 4.0

# 判据几何极计于出生点运行：起点不在 (0, -0.15) 附近时"直线正穿障碍"的前提不成立
# （例如上一条判据把车开走后直接接着跑，会得到误导性的 FAIL）。
EXPECTED_START_X = 0.0
EXPECTED_START_Y = -0.15
START_TOLERANCE_M = 0.5

# 障碍与半宽取自 worlds/height_gate_test.sdf 的 obstacle_mid: pose (0, 2.0)、size 0.4×0.4×0.9。
OBSTACLE_X = 0.0
OBSTACLE_Y = 2.0
OBSTACLE_HALF = 0.20
ROBOT_RADIUS = 0.25

GOAL_TOLERANCE_M = 0.35
# 几何下限是 OBSTACLE_HALF + ROBOT_RADIUS = 0.45；取 0.30 作判据下限，留出
# 定位误差与 MPPI 允许的贴近余量，但仍明显大于"直穿"时的 0。
MIN_LATERAL_DETOUR_M = 0.30
# 车心到障碍中心的最小距离。低于 OBSTACLE_HALF + ROBOT_RADIUS 说明已经压到障碍上。
MIN_CLEARANCE_M = 0.40
SERVER_WAIT_S = 30.0
NAV_TIMEOUT_S = 120.0


class AvoidanceVerifier:
    def __init__(self, node) -> None:
        self.node = node
        self.gt_poses: list[tuple[float, float]] = []
        self.latest_gt: Odometry | None = None
        self.latest_odom: Odometry | None = None
        self.plan: list[tuple[float, float]] | None = None
        self.gt_guard = GroundTruthGuard(node)

        # 位姿用 Gazebo 真值：判"有没有真的绕过物理障碍"必须用物理真值，
        # 用 LIO /odom 会把定位误差混进几何判据。
        node.create_subscription(
            Odometry, "/sim/odometry_gt", self._on_gt, qos_profile_sensor_data
        )
        # /odom（fake_yaw_base 在 odom 中的位姿）只用于解 T_odom←world，把世界系
        # 目标换算到 Nav2 接受的 map/odom 系。Best Effort 发布，同 QoS 订阅。
        node.create_subscription(
            Odometry, "/odom", self._on_odom, qos_profile_sensor_data
        )
        node.create_subscription(Path, "/plan", self._on_plan, qos_profile_sensor_data)

    def _on_gt(self, msg: Odometry) -> None:
        # bridge 中途断开时轨迹会**停在断开那一刻**，绕行量与净空都按残缺轨迹算 ——
        # 有可能算出更"漂亮"的数字。守卫保证这种情况显式失败。
        self.gt_guard.observe(msg)
        self.latest_gt = msg
        self.gt_poses.append((msg.pose.pose.position.x, msg.pose.pose.position.y))

    def _on_odom(self, msg: Odometry) -> None:
        self.latest_odom = msg

    def _on_plan(self, msg: Path) -> None:
        if self.plan is None and msg.poses:
            self.plan = [(p.pose.position.x, p.pose.position.y) for p in msg.poses]

    def spin(self, duration_s: float) -> None:
        deadline = time.monotonic() + duration_s
        while time.monotonic() < deadline:
            rclpy.spin_once(self.node, timeout_sec=0.1)

    def wait_pose(self) -> bool:
        deadline = time.monotonic() + 60.0
        while time.monotonic() < deadline:
            self.spin(0.2)
            if self.gt_poses and self.latest_odom is not None:
                return True
        return False

    def odom_world_transform(self) -> tuple[float, float, float]:
        """由同刻真值/odom 位姿对解 T_odom←world（车静止时采样，两帧即一致）。"""
        assert self.latest_gt is not None and self.latest_odom is not None
        gt_pose = self.latest_gt.pose.pose
        odom_pose = self.latest_odom.pose.pose
        gt_yaw = yaw_from_quaternion(
            gt_pose.orientation.x,
            gt_pose.orientation.y,
            gt_pose.orientation.z,
            gt_pose.orientation.w,
        )
        odom_yaw = yaw_from_quaternion(
            odom_pose.orientation.x,
            odom_pose.orientation.y,
            odom_pose.orientation.z,
            odom_pose.orientation.w,
        )
        return derive_odom_from_world(
            (gt_pose.position.x, gt_pose.position.y, gt_yaw),
            (odom_pose.position.x, odom_pose.position.y, odom_yaw),
        )


def _path_length(poses: list[tuple[float, float]]) -> float:
    return sum(
        math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(poses, poses[1:])
    )


def _max_lateral_offset(
    poses: list[tuple[float, float]],
    start: tuple[float, float],
    goal: tuple[float, float],
) -> float:
    """轨迹相对 start->goal 直线的最大横向偏移。"""
    dx, dy = goal[0] - start[0], goal[1] - start[1]
    length = math.hypot(dx, dy)
    if length < 1e-9:
        return 0.0
    ux, uy = dx / length, dy / length
    worst = 0.0
    for x, y in poses:
        # 只统计"位于障碍附近的那一段"：终点附近的收敛抖动不算绕行。
        along = (x - start[0]) * ux + (y - start[1]) * uy
        obstacle_along = (OBSTACLE_X - start[0]) * ux + (OBSTACLE_Y - start[1]) * uy
        if abs(along - obstacle_along) > 1.0:
            continue
        cross = abs(-(x - start[0]) * uy + (y - start[1]) * ux)
        worst = max(worst, cross)
    return worst


def _min_clearance(poses: list[tuple[float, float]]) -> float:
    return min(
        (math.hypot(x - OBSTACLE_X, y - OBSTACLE_Y) for x, y in poses),
        default=float("inf"),
    )


def main() -> int:
    rclpy.init()
    node = rclpy.create_node("verify_obstacle_avoidance")
    verifier = AvoidanceVerifier(node)
    failures: list[str] = []

    try:
        if not verifier.wait_pose():
            print("FAIL: 收不到 /sim/odometry_gt；需要先启动 simulation_bringup")
            return 2

        client = ActionClient(node, NavigateToPose, "navigate_to_pose")
        print(f"waiting for navigate_to_pose action server (max {SERVER_WAIT_S:.0f}s)...")
        if not client.wait_for_server(timeout_sec=SERVER_WAIT_S):
            print("FAIL: navigate_to_pose 不可用；Nav2 lifecycle 可能未 active")
            return 2

        start = verifier.gt_poses[-1]
        start_offset = math.hypot(start[0] - EXPECTED_START_X, start[1] - EXPECTED_START_Y)
        if start_offset > START_TOLERANCE_M:
            print(
                f"FAIL: 车不在出生点（当前 ({start[0]:+.3f}, {start[1]:+.3f})，"
                f"距预期 ({EXPECTED_START_X:+.2f}, {EXPECTED_START_Y:+.2f}) "
                f"{start_offset:.3f} m > {START_TOLERANCE_M}）。\n"
                "      判据几何（起点->目标直线正穿障碍）只在出生点成立；"
                "先重启 simulation_bringup 再跑。"
            )
            return 1
        verifier.gt_poses.clear()
        verifier.gt_poses.append(start)

        # 世界系目标 -> odom 系。LIO 世界系 yaw 不可观（倒置安装下当前 Rx(π) gauge
        # 与安装外参组合后实测差
        # 约 90°），直接把世界坐标发进 map 系会把目标送错地方，判据退化成
        # "导航到任意可达点"。详见模块 docstring。
        t_odom_world = verifier.odom_world_transform()
        goal_odom_x, goal_odom_y = transform_xy(GOAL_X, GOAL_Y, t_odom_world)

        goal = NavigateToPose.Goal()
        goal.pose = PoseStamped()
        goal.pose.header.frame_id = "map"
        goal.pose.header.stamp = node.get_clock().now().to_msg()
        goal.pose.pose.position.x = goal_odom_x
        goal.pose.pose.position.y = goal_odom_y
        goal.pose.pose.orientation.w = 1.0

        print(f"start (Gazebo 真值) = ({start[0]:+.3f}, {start[1]:+.3f})")
        print(
            f"goal (世界系)       = ({GOAL_X:+.2f}, {GOAL_Y:+.2f})  "
            f"-> odom 系 ({goal_odom_x:+.2f}, {goal_odom_y:+.2f})"
        )
        print(
            f"  T_odom<-world     = yaw {math.degrees(t_odom_world[0]):+.1f} deg, "
            f"t ({t_odom_world[1]:+.2f}, {t_odom_world[2]:+.2f})"
        )
        print(
            f"障碍 obstacle_mid   = ({OBSTACLE_X:+.2f}, {OBSTACLE_Y:+.2f})"
            f"  半宽 {OBSTACLE_HALF}，车半径 {ROBOT_RADIUS}"
        )
        print("起点->目标的直线正穿障碍中心，必须绕行。\n")

        # goal response 的等待要给足：本机实测在负载较高时 bt_navigator 会刷
        # "Failed to send goal response (timeout): client will not receive response"，
        # 此时 goal 其实**已被接受并在执行**，只是响应没送达。等太短会误报"未被接受"。
        send_future = client.send_goal_async(goal)
        rclpy.spin_until_future_complete(node, send_future, timeout_sec=60.0)
        handle = send_future.result()
        if handle is None or not handle.accepted:
            print(
                "FAIL: goal 未被接受（若日志里有 'Failed to send goal response'，"
                "是 DDS 响应丢失而非真拒绝，重跑即可）"
            )
            return 1

        result_future = handle.get_result_async()
        deadline = time.time() + NAV_TIMEOUT_S
        while not result_future.done() and time.time() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)

        status = None
        if result_future.done():
            wrapped = result_future.result()
            if wrapped is not None:
                status = wrapped.status
        else:
            print(f"note: {NAV_TIMEOUT_S:.0f}s 内未返回，主动取消")
            cancel_future = handle.cancel_goal_async()
            rclpy.spin_until_future_complete(node, cancel_future, timeout_sec=5.0)

        verifier.spin(1.0)

        poses = verifier.gt_poses
        final = poses[-1]
        distance = math.hypot(final[0] - GOAL_X, final[1] - GOAL_Y)
        straight = math.hypot(GOAL_X - start[0], GOAL_Y - start[1])
        travelled = _path_length(poses)
        detour = _max_lateral_offset(poses, start, (GOAL_X, GOAL_Y))
        clearance = _min_clearance(poses)

        print(f"final pose        = ({final[0]:+.3f}, {final[1]:+.3f})")
        print(f"distance to goal  = {distance:.3f} m  (tolerance {GOAL_TOLERANCE_M})")
        print(f"直线距离          = {straight:.3f} m")
        print(f"实际路程          = {travelled:.3f} m")
        print(
            f"障碍段最大横向绕行= {detour:.3f} m  (min {MIN_LATERAL_DETOUR_M})"
        )
        print(f"最小净空(车心-障碍)= {clearance:.3f} m  (min {MIN_CLEARANCE_M})")
        print(f"action status     = {status if status is not None else 'timeout'}")
        if verifier.plan:
            print(f"首条全局路径点数  = {len(verifier.plan)}")

        print(f"ground truth      = {verifier.gt_guard.describe()}")

        # 判据 0：真值必须仍在更新。下面四条全部基于真值轨迹，bridge 断开会让轨迹
        # 停在断开那一刻，绕行量/净空按残缺轨迹算，可能反而更"漂亮"。
        gt_ok, gt_why = verifier.gt_guard.check()
        if not gt_ok:
            failures.append(gt_why)

        # 判据 1：到达目标。撞停在障碍前会失败。
        if status != GoalStatus.STATUS_SUCCEEDED:
            failures.append(f"NavigateToPose 未成功（status={status}）")
        if distance > GOAL_TOLERANCE_M:
            failures.append(f"未到达目标（距 {distance:.3f} m > {GOAL_TOLERANCE_M}）")

        # 判据 2（核心）：真的横向绕行过。没有这条，"直穿过去"也能满足判据 1。
        if detour < MIN_LATERAL_DETOUR_M:
            failures.append(
                f"障碍附近横向只让开 {detour:.3f} m < {MIN_LATERAL_DETOUR_M} —— "
                "车基本是直穿，说明障碍没进 costmap（先跑 verify_height_gate）"
            )

        # 判据 3：没有蹭到障碍。
        if clearance < MIN_CLEARANCE_M:
            failures.append(
                f"车心一度距障碍中心仅 {clearance:.3f} m < {MIN_CLEARANCE_M}，"
                "已压到障碍体上"
            )

        # 判据 4：绕行必然多走路。与判据 2 互补，捕捉"直线走 + 终点凑巧偏"的情形。
        if travelled < straight * 1.03:
            failures.append(
                f"路程 {travelled:.3f} m 几乎等于直线 {straight:.3f} m，不像绕行"
            )

        if failures:
            print("\nFAIL: 绕障判据未通过：")
            for failure in failures:
                print(f"  - {failure}")
            return 1

        print("\nPASS: 车绕过了正挡在目标前的障碍，全程保持净空并到达目标")
        return 0
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    sys.exit(main())
