#!/usr/bin/env python3
"""导航闭环判据：发一个 goal，断言车真的走到了，且没撞上障碍。

这是运行时脚本（不是 pytest 用例），需要 simulation_bringup 已在运行：

    ros2 launch sentry_simulation simulation_bringup.launch.py
    ros2 run sentry_simulation verify_nav_loop

为什么需要它：`verify_height_gate` 只验静止几何（障碍点是否穿过 costmap 高度门）。
车不动时，下面这些**全都验不到**，而它们恰好是"看起来在跑、实际不工作"的高发区：

  * MPPI 输出的速度到底合不合理（只知道有输出，不知道对不对）
  * goal checker 能否判成功——`yaw_goal_tolerance: 6.30` 这个绕道方案（因为 NUC 上
    PositionGoalChecker 未注册）在静止下永远验不到
  * TF 在运动中是否还成立（时间容差、外推）
  * 避障是否真的避（障碍进了 costmap ≠ 路径会绕开）
  * progress_checker 的 required_movement_radius 会不会误判卡死
  * cmd_vel_adapter 的 TF 旋转方向对不对（方向错会表现为走偏/绕圈而不是走直）

闭环路径（没有独立的"反馈话题"，环是通过物理世界闭合的）：

    Nav2 规划 -> cmd_vel_nav2_result -> cmd_vel_adapter -> /cmd_vel_sim
      -> sim_chassis_executor -> VelocityControl -> 雷达/IMU 观测到自身运动
      -> Point-LIO -> pose_adapter -> /odom + TF -> Nav2 下一周期读到新位姿

所以只要车不动，LIO 就永远观测到静止，Nav2 永远读到同一个位姿——环是断的。

判据（全部通过才退出 0）：
  1. 位姿真的变化了（排除"命令发了但车没动"）
  2. 到达目标 XY 容差内（排除"能动但到不了"）
  3. 全程与已知障碍保持安全距离（排除"到了但穿过障碍"）
  4. 全程 cmd_vel 非零过（排除"靠物理漂移蹭过去"）
"""

import math
import sys
import time

import rclpy
from geometry_msgs.msg import PoseStamped, Twist
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry, Path
from rclpy.action import ActionClient
from rclpy.qos import qos_profile_sensor_data
from action_msgs.msg import GoalStatus
from sentry_simulation.ground_truth_guard import GroundTruthGuard

# 目标取 map +x 方向 3 m；倒置安装时不能把 map +x 直接解释为车头前方。V1 不允许 Nav2 控制底盘 yaw，但 2026-08-05 换成
# VelocityControl 后已经支持 chassis 局部系的 vx/vy，旧版“仿真不能横移”的限制已失效。
# obstacle_low 位于 (2.0, 1.6)，+x 直线路径无障碍。
# 避障能力由 verify_height_gate（障碍是否进 costmap）与本脚本的 clearance 判据覆盖。
GOAL_X = 3.0
GOAL_Y = 0.0

# 与 nav2_params_simulation.yaml 的 xy_goal_tolerance 一致，留一点余量。
GOAL_XY_TOLERANCE = 0.35

# 已知障碍中心与安全半径（障碍半宽 0.2 + 车 robot_radius 0.25 - 允许贴近的余量）。
OBSTACLES = [
    ("obstacle_low", 2.0, 1.6, 0.30),
    ("obstacle_mid", 0.0, 2.0, 0.30),
    ("obstacle_tall", -2.5, 0.0, 0.30),
]

MIN_POSE_TRAVEL = 0.5      # 位姿至少要变化这么多米，才算"真的动了"
NAV_TIMEOUT_S = 90.0       # 3 m 路程在 vx_max=1.5 下极宽裕
SERVER_WAIT_S = 30.0


class NavLoopVerifier:
    def __init__(self, node) -> None:
        self._node = node
        self._poses: list = []
        self._max_cmd_speed = 0.0
        self._cmd_vel_seen = 0
        self._ground_truth_poses: list = []
        self._odom_poses: list = []
        self._commands = {
            "Nav2": [],
            "adapter": [],
            "executor": [],
        }
        self._first_plan = None
        self._gt_guard = GroundTruthGuard(node)

        # 用 TF 而不是 /odom 取位姿：/odom 的 twist 恒为零（Point-LIO 不填 twist），
        # 而位置本身两者一致；用 TF 还能顺带验证 map->odom->fake_yaw_base 整条链可查。
        from tf2_ros import Buffer, TransformListener

        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, node)

        node.create_subscription(
            Twist,
            "/cmd_vel_nav2_result",
            lambda msg: self._on_command("Nav2", msg),
            qos_profile_sensor_data,
        )
        node.create_subscription(
            Twist,
            "/cmd_vel_sim",
            lambda msg: self._on_command("adapter", msg),
            qos_profile_sensor_data,
        )
        node.create_subscription(
            Twist,
            "/cmd_vel_chassis_sim",
            lambda msg: self._on_command("executor", msg),
            qos_profile_sensor_data,
        )
        node.create_subscription(
            Odometry,
            "/sim/odometry_gt",
            self._on_ground_truth,
            qos_profile_sensor_data,
        )
        node.create_subscription(
            Odometry, "/odom", self._on_odom, qos_profile_sensor_data
        )
        node.create_subscription(Path, "/plan", self._on_plan, qos_profile_sensor_data)

    def _on_command(self, stage: str, msg: Twist) -> None:
        self._commands[stage].append((msg.linear.x, msg.linear.y, msg.angular.z))
        if stage != "adapter":
            return
        speed = math.hypot(msg.linear.x, msg.linear.y)
        self._cmd_vel_seen += 1
        self._max_cmd_speed = max(self._max_cmd_speed, speed)

    def _on_ground_truth(self, msg: Odometry) -> None:
        # 真值在本判据里用于诊断对照（真值路程 vs LIO 路程）。bridge 断开后会拿到
        # transient_local 陈旧缓存，对照结论会失真，所以照样过守卫。
        self._gt_guard.observe(msg)
        self._ground_truth_poses.append(
            (msg.pose.pose.position.x, msg.pose.pose.position.y)
        )

    def _on_odom(self, msg: Odometry) -> None:
        self._odom_poses.append((msg.pose.pose.position.x, msg.pose.pose.position.y))

    def _on_plan(self, msg: Path) -> None:
        if self._first_plan is None and msg.poses:
            self._first_plan = [
                (pose.pose.position.x, pose.pose.position.y) for pose in msg.poses
            ]

    def sample_pose(self) -> bool:
        """采一次 map->fake_yaw_base，成功则记录。"""
        try:
            tf = self._tf_buffer.lookup_transform(
                "map", "fake_yaw_base", rclpy.time.Time()
            )
        except Exception:
            return False
        self._poses.append(
            (tf.transform.translation.x, tf.transform.translation.y)
        )
        return True

    @property
    def poses(self) -> list:
        return self._poses

    @property
    def max_cmd_speed(self) -> float:
        return self._max_cmd_speed

    @property
    def cmd_vel_count(self) -> int:
        return self._cmd_vel_seen

    def travelled(self) -> float:
        """总路程（不是直线距离），能区分"走过去"和"抖动"。"""
        total = 0.0
        for (x0, y0), (x1, y1) in zip(self._poses, self._poses[1:]):
            total += math.hypot(x1 - x0, y1 - y0)
        return total

    @staticmethod
    def path_length(poses: list) -> float:
        return sum(
            math.hypot(x1 - x0, y1 - y0)
            for (x0, y0), (x1, y1) in zip(poses, poses[1:])
        )

    def ground_truth_check(self) -> tuple[bool, str]:
        return self._gt_guard.check()

    def print_chain_diagnostics(self) -> None:
        print("\n链路诊断：")
        print(f"  {self._gt_guard.describe()}")
        if self._first_plan:
            plan_start = self._first_plan[0]
            plan_end = self._first_plan[-1]
            line_dx = plan_end[0] - plan_start[0]
            line_dy = plan_end[1] - plan_start[1]
            line_length = math.hypot(line_dx, line_dy)
            if line_length > 1e-9:
                max_cross = max(
                    abs(
                        -(x - plan_start[0]) * line_dy / line_length
                        + (y - plan_start[1]) * line_dx / line_length
                    )
                    for x, y in self._first_plan
                )
            else:
                max_cross = 0.0
            print(
                f"  首条全局路径：点数={len(self._first_plan)}，"
                f"path={self.path_length(self._first_plan):.3f} m，"
                f"端点直线={line_length:.3f} m，max cross={max_cross:.3f} m"
            )
        if self._ground_truth_poses:
            final = self._ground_truth_poses[-1]
            print(
                f"  Gazebo 真值 final=({final[0]:+.3f}, {final[1]:+.3f})，"
                f"path={self.path_length(self._ground_truth_poses):.3f} m"
            )
        if self._odom_poses:
            final = self._odom_poses[-1]
            print(
                f"  LIO /odom   final=({final[0]:+.3f}, {final[1]:+.3f})，"
                f"path={self.path_length(self._odom_poses):.3f} m"
            )
        for stage, samples in self._commands.items():
            nonzero = [sample for sample in samples if math.hypot(sample[0], sample[1]) > 1e-3]
            if not samples:
                print(f"  {stage:8s} 速度：无消息")
                continue
            if nonzero:
                mean_vx = sum(sample[0] for sample in nonzero) / len(nonzero)
                mean_vy = sum(sample[1] for sample in nonzero) / len(nonzero)
                max_vy = max(abs(sample[1]) for sample in nonzero)
            else:
                mean_vx = mean_vy = max_vy = 0.0
            print(
                f"  {stage:8s} 速度：总数={len(samples)}，非零={len(nonzero)}，"
                f"非零均值=({mean_vx:+.3f}, {mean_vy:+.3f})，max|vy|={max_vy:.3f}"
            )

    def min_obstacle_clearance(self) -> tuple:
        """世界坐标障碍与 Gazebo 真值比较；不能混入可能旋转 90° 的 map/odom 轨迹。"""
        worst = (None, float("inf"))
        for name, ox, oy, _ in OBSTACLES:
            closest = min(
                (math.hypot(x - ox, y - oy) for x, y in self._ground_truth_poses),
                default=float("inf"),
            )
            if closest < worst[1]:
                worst = (name, closest)
        return worst


def main() -> int:
    rclpy.init()
    node = rclpy.create_node("verify_nav_loop")
    verifier = NavLoopVerifier(node)
    nav_timeout_s = float(node.declare_parameter("nav_timeout_s", NAV_TIMEOUT_S).value)
    if not math.isfinite(nav_timeout_s) or nav_timeout_s <= 0.0:
        print("FAIL: nav_timeout_s 必须是有限且 > 0 的数")
        node.destroy_node()
        rclpy.shutdown()
        return 2

    client = ActionClient(node, NavigateToPose, "navigate_to_pose")
    print(f"waiting for navigate_to_pose action server (max {SERVER_WAIT_S:.0f}s)...")
    deadline = time.time() + SERVER_WAIT_S
    while not client.server_is_ready() and time.time() < deadline:
        rclpy.spin_once(node, timeout_sec=0.5)
        client.wait_for_server(timeout_sec=0.1)
    if not client.server_is_ready():
        print("FAIL: navigate_to_pose action server 未就绪；Nav2 可能没起来或没 active")
        node.destroy_node()
        rclpy.shutdown()
        return 2

    # 等 TF 链可查，并记下起始位姿。
    print("waiting for map->fake_yaw_base TF...")
    deadline = time.time() + 20.0
    while not verifier.sample_pose() and time.time() < deadline:
        rclpy.spin_once(node, timeout_sec=0.5)
    if not verifier.poses:
        print("FAIL: 20s 内查不到 map->fake_yaw_base；定位链未闭合")
        node.destroy_node()
        rclpy.shutdown()
        return 2
    start = verifier.poses[0]
    print(f"start pose = ({start[0]:.3f}, {start[1]:.3f})")

    goal = NavigateToPose.Goal()
    goal.pose = PoseStamped()
    goal.pose.header.frame_id = "map"
    goal.pose.header.stamp = node.get_clock().now().to_msg()
    goal.pose.pose.position.x = GOAL_X
    goal.pose.pose.position.y = GOAL_Y
    goal.pose.pose.orientation.w = 1.0
    print(f"sending goal = ({GOAL_X:.2f}, {GOAL_Y:.2f})")

    send_future = client.send_goal_async(goal)
    rclpy.spin_until_future_complete(node, send_future, timeout_sec=15.0)
    handle = send_future.result()
    if handle is None or not handle.accepted:
        print("FAIL: goal 被拒绝或发送超时")
        node.destroy_node()
        rclpy.shutdown()
        return 1

    result_future = handle.get_result_async()
    deadline = time.time() + nav_timeout_s
    while not result_future.done() and time.time() < deadline:
        rclpy.spin_once(node, timeout_sec=0.2)
        verifier.sample_pose()

    timed_out = not result_future.done()
    action_status = None
    if timed_out:
        print(
            f"note: {nav_timeout_s:.0f}s 内 action 未返回；主动取消并判失败，"
            "仍采实际位姿用于诊断"
        )
        cancel_future = handle.cancel_goal_async()
        rclpy.spin_until_future_complete(node, cancel_future, timeout_sec=5.0)
    else:
        wrapped_result = result_future.result()
        if wrapped_result is not None:
            action_status = wrapped_result.status

    # 收尾再采一会儿，确保拿到最终位姿。
    for _ in range(10):
        rclpy.spin_once(node, timeout_sec=0.1)
        verifier.sample_pose()

    final = verifier.poses[-1]
    goal_dist = math.hypot(final[0] - GOAL_X, final[1] - GOAL_Y)
    travelled = verifier.travelled()
    worst_name, worst_clearance = verifier.min_obstacle_clearance()
    required_clearance = next(
        (r for n, _, _, r in OBSTACLES if n == worst_name), 0.30
    )

    print()
    print(f"final pose        = ({final[0]:.3f}, {final[1]:.3f})")
    print(f"distance to goal  = {goal_dist:.3f} m  (tolerance {GOAL_XY_TOLERANCE})")
    print(f"path length       = {travelled:.3f} m  (min {MIN_POSE_TRAVEL})")
    print(f"pose samples      = {len(verifier.poses)}")
    print(f"cmd_vel messages  = {verifier.cmd_vel_count}, max speed = {verifier.max_cmd_speed:.3f} m/s")
    print(f"closest obstacle  = {worst_name} at {worst_clearance:.3f} m (min {required_clearance})")
    print(f"action status     = {action_status if action_status is not None else 'timeout'}")
    verifier.print_chain_diagnostics()

    failures = []

    # 真值只用于诊断对照，不参与到点判定，所以这里不是硬失败 —— 但必须显式提示，
    # 否则"真值路程 vs LIO 路程"这组对照会被静默地拿陈旧缓存算。
    gt_ok, gt_why = verifier.ground_truth_check()
    if not gt_ok:
        print(f"\nWARN: 真值对照不可用 —— {gt_why}")

    if timed_out:
        failures.append("NavigateToPose 超时，已主动取消 goal。")
    elif action_status != GoalStatus.STATUS_SUCCEEDED:
        failures.append(f"NavigateToPose 未成功，action status={action_status}。")

    # 判据 1：车真的动了。命令发了但车不动，是控制下行没接通的典型症状。
    if travelled < MIN_POSE_TRAVEL:
        failures.append(
            f"位姿几乎没变（路程 {travelled:.3f} m < {MIN_POSE_TRAVEL}）。"
            " 控制下行可能未接通：检查 /cmd_vel_sim 是否有发布者、"
            " cmd_vel_adapter 是否启动、TF fake_yaw_base->big_yaw_link 是否可查。"
        )

    # 判据 2：cmd_vel 真的非零过。区分"车动了"是被指令驱动还是物理漂移。
    if verifier.cmd_vel_count == 0:
        failures.append("/cmd_vel_sim 上一条消息都没有；cmd_vel_adapter 没在发。")
    elif verifier.max_cmd_speed < 1e-3:
        failures.append(
            "cmd_vel 全程为零速。cmd_vel_adapter 在 TF 不可用/stale 时会输出零速，"
            " 检查它的 status 诊断。"
        )

    # 判据 3：到达目标。这是 goal checker 语义唯一的实测手段。
    if goal_dist > GOAL_XY_TOLERANCE:
        failures.append(
            f"未到达目标（距 {goal_dist:.3f} m > {GOAL_XY_TOLERANCE}）。"
            " 若车在动却到不了，检查 goal checker（yaw_goal_tolerance 绕道方案）、"
            " progress_checker 是否误判、以及 cmd_vel 旋转方向是否正确。"
        )

    # 判据 4：没撞障碍。障碍进 costmap ≠ 路径会绕开。
    if worst_clearance < required_clearance:
        failures.append(
            f"与 {worst_name} 的最近距离 {worst_clearance:.3f} m 小于安全阈值"
            f" {required_clearance}。避障未生效——先跑 verify_height_gate 确认障碍"
            " 是否进了 costmap。"
        )

    node.destroy_node()
    rclpy.shutdown()

    if failures:
        print()
        for item in failures:
            print(f"FAIL: {item}")
        return 1

    print()
    print("PASS: 导航闭环成立——车被指令驱动、走到了目标、且全程避开障碍。")
    return 0


if __name__ == "__main__":
    sys.exit(main())
