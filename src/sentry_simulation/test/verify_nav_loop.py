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
  * progress_checker 的 required_movement_radius 会不会误判卡死

本判据**不**证明：绕障（这条 +x 路线上没有障碍，绕障由 verify_obstacle_avoidance
覆盖）；cmd_vel_adapter 的旋转方向（默认套件云台恒 0，adapter 只走恒等分支，非零角
由 verify_gimbal_decoupling / verify_spin_nav 覆盖）。

闭环路径（没有独立的"反馈话题"，环是通过物理世界闭合的）：

    Nav2 规划 -> cmd_vel_nav2_result -> cmd_vel_adapter -> /cmd_vel_sim
      -> sim_chassis_executor -> VelocityControl -> 雷达/IMU 观测到自身运动
      -> Point-LIO -> pose_adapter -> /odom + TF -> Nav2 下一周期读到新位姿

所以只要车不动，LIO 就永远观测到静止，Nav2 永远读到同一个位姿——环是断的。

判据（全部通过才退出 0）：
  1. 位姿真的变化了（排除"命令发了但车没动"）
  2. 到达目标 XY 容差内（排除"能动但到不了"）
  3. 车体外包采样及插值轨迹未接触世界箱体（真值包络最小间隙，见 footprint_clearance）
  4. 全程 cmd_vel 非零过（排除"靠物理漂移蹭过去"）

退出码：0 通过；1 业务失败；2 试验无效（含真值缺失/断流/缺口——第 3 条依赖真值，
无真值时不能把"没算出接触"当作"没接触"）。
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
from sentry_simulation import footprint_clearance
from sentry_simulation.ground_truth_guard import GroundTruthGuard
from sentry_simulation.odom_world_transform import yaw_from_quaternion

# 目标取 map +x 方向 3 m；倒置安装时不能把 map +x 直接解释为车头前方。V1 不允许 Nav2 控制底盘 yaw，但 2026-08-05 换成
# VelocityControl 后已经支持 chassis 局部系的 vx/vy，旧版“仿真不能横移”的限制已失效。
# obstacle_low 位于 (2.0, 1.6)，+x 直线路径无障碍；本脚本的接触判据在这条路线上不构成约束，
# 绕障由 verify_obstacle_avoidance 覆盖。
GOAL_X = 3.0
GOAL_Y = 0.0

# 比 nav2_params_simulation.yaml 的 xy_goal_tolerance（0.15）宽：本判据只验"能到"，
# 不验到点精度。
GOAL_XY_TOLERANCE = 0.35

MIN_POSE_TRAVEL = 0.5      # 位姿至少要变化这么多米，才算"真的动了"
NAV_TIMEOUT_S = 90.0       # 3 m 路程在 vx_max=1.5 下极宽裕
SERVER_WAIT_S = 30.0


class NavLoopVerifier:
    def __init__(self, node) -> None:
        self._node = node
        self._poses: list = []
        self._max_cmd_speed = 0.0
        self._cmd_vel_seen = 0
        # 真值样本 (x, y, yaw) 与其 header 戳（秒）；发 goal 时只保留最后一条作为起点锚。
        self._ground_truth_poses: list = []
        self._ground_truth_stamps: list = []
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
        q = msg.pose.pose.orientation
        self._ground_truth_poses.append((
            msg.pose.pose.position.x,
            msg.pose.pose.position.y,
            yaw_from_quaternion(q.x, q.y, q.z, q.w),
        ))
        self._ground_truth_stamps.append(
            msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        )

    def begin_motion_window(self) -> None:
        """发 goal 前调用：之前的静止样本只留最后一条，作为运动段起点。"""
        self._ground_truth_poses = self._ground_truth_poses[-1:]
        self._ground_truth_stamps = self._ground_truth_stamps[-1:]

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
            math.hypot(b[0] - a[0], b[1] - a[1])
            for a, b in zip(poses, poses[1:])
        )

    def ground_truth_check(self) -> tuple[bool, str]:
        return self._gt_guard.check()

    def ground_truth_coverage(self) -> tuple[bool, str]:
        """接触判据需要整段真值，不只是结束时还新鲜：样本数、戳单调与最大间隔。"""
        stamps = self._ground_truth_stamps
        if len(stamps) < 2:
            return False, f"运动段只有 {len(stamps)} 条真值，无法覆盖轨迹"
        if any(b < a for a, b in zip(stamps, stamps[1:])):
            return False, "真值 header 戳回退，运动段轨迹不可比"
        gap = footprint_clearance.max_sample_gap_s(stamps)
        if gap > footprint_clearance.MAX_SAMPLE_GAP_S:
            return False, (
                f"真值样本最大间隔 {gap:.3f} s > {footprint_clearance.MAX_SAMPLE_GAP_S} s，"
                "中间轨迹未被观测"
            )
        return True, ""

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
        """(最近箱体, 采样最小间隙, 插值最小间隙)；无真值样本时全为 None。

        世界系箱体只能与 Gazebo 真值比较，不能混入可能旋转 90° 的 map/odom 轨迹。
        """
        return footprint_clearance.min_clearance(self._ground_truth_poses)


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

    verifier.begin_motion_window()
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
    worst_name, sampled_gap, interpolated_gap = verifier.min_obstacle_clearance()

    print()
    print(f"final pose        = ({final[0]:.3f}, {final[1]:.3f})")
    print(f"distance to goal  = {goal_dist:.3f} m  (tolerance {GOAL_XY_TOLERANCE})")
    print(f"path length       = {travelled:.3f} m  (min {MIN_POSE_TRAVEL})")
    print(f"pose samples      = {len(verifier.poses)}")
    print(f"cmd_vel messages  = {verifier.cmd_vel_count}, max speed = {verifier.max_cmd_speed:.3f} m/s")
    if worst_name is None:
        print("footprint gap     = 无真值样本，无法计算")
    else:
        print(
            f"footprint gap     = {worst_name}：采样最小 {sampled_gap:.3f} m，"
            f"插值下界 {interpolated_gap:.3f} m（须 > 0）"
        )
    print(
        "gt sample gap     = "
        f"{footprint_clearance.max_sample_gap_s(verifier._ground_truth_stamps):.3f} s"
        f"（上限 {footprint_clearance.MAX_SAMPLE_GAP_S}）"
    )
    print(f"action status     = {action_status if action_status is not None else 'timeout'}")
    verifier.print_chain_diagnostics()

    print("接触范围：仅真值采样及线性插值轨迹；不证明采样之间的真实物理运动无碰撞。")

    failures = []
    invalid = []

    # 第 3 条接触判据完全依赖真值：真值不可用、断流或有缺口时，"没算出接触"不等于
    # "没接触"，本轮只能判无效，不能 PASS。
    gt_ok, gt_why = verifier.ground_truth_check()
    if not gt_ok:
        invalid.append(gt_why)
    coverage_ok, coverage_why = verifier.ground_truth_coverage()
    if not coverage_ok:
        invalid.append(coverage_why)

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

    # 判据 4：车体外包未接触世界箱体。插值下界只约束线性插值轨迹，不证明未观测的真实运动。
    if not invalid and interpolated_gap is not None and interpolated_gap <= 0.0:
        failures.append(
            f"车体外包与 {worst_name} 的插值最小间隙 {interpolated_gap:.3f} m <= 0"
            f"（采样最小 {sampled_gap:.3f} m），采样与插值轨迹无接触判据未通过。"
        )

    node.destroy_node()
    rclpy.shutdown()

    if failures:
        print()
        for item in failures:
            print(f"FAIL: {item}")
        for item in invalid:
            print(f"INVALID: {item}")
        return 1
    if invalid:
        print()
        for item in invalid:
            print(f"INVALID: {item}")
        print("INVALID: 真值不可信，接触判据无法判定；本轮既不是 PASS 也不是业务 FAIL。")
        return 2

    print()
    print(
        "PASS: 导航闭环成立——车被指令驱动、Nav2 报 SUCCEEDED、走到了目标，"
        "且真值包络采样及插值轨迹未接触世界箱体（本路线不检验绕障）。"
    )
    return 0


if __name__ == "__main__":
    sys.exit(main())
