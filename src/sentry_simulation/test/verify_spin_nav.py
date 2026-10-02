#!/usr/bin/env python3
# pyright: reportMissingImports=false, reportAttributeAccessIssue=false, reportOptionalMemberAccess=false

"""小陀螺判据：持续自旋 + 导航同时进行，断言两者都成立且 LIO 不漂飞。

为什么需要这条：`verify_nav_loop` 的底盘全程不转向，`verify_gimbal_decoupling` 只在
**不导航**时转 30° 云台。实车哨兵的常态是"底盘自旋（小陀螺）+ 云台对敌 + 同时导航"，
三件事同时发生。本判据补第一个复合工况：底盘持续自旋时——

  * `cmd_vel_adapter` 的第一级旋转 R(θ)ᵀ 里 θ 不再是小量，而是随时间连续增长；
    旋转矩阵方向错一个符号，车会原地画圈而不是走向目标（`verify_nav_loop` 的
    恒等旋转下该错误不可见）
  * Point-LIO 的传感器（雷达+IMU 挂在云台上，仿真里云台随底盘转）持续旋转，
    LIO 必须在旋转+平移复合运动下保持跟踪——这是对定位栈真正的压力工况
  * Nav2 读到的 fake_yaw_base yaw 是**锁定**的（pose_adapter 启动时锁 yaw_init），
    自旋对 Nav2 完全不可见，速度链必须自己消化旋转

速度链（自旋时 θ = ψ + φ，ψ = 底盘累计转角，φ = 云台关节角）：

    Nav2 (fake_yaw_base 系，yaw 锁定)
      -> cmd_vel_adapter: v_G = R(θ)ᵀ · v_F          [θ 来自 LIO 推算的 TF]
      -> sim_chassis_executor: v_C = R(φ) · v_G      [φ 来自 Gazebo 关节真值]
      => v_C = R(φ)·R(ψ+φ)ᵀ·v_F = R(-ψ)·v_F

即车在世界系的运动方向与自旋角 ψ 无关——这是本判据对 cmd_vel_adapter 的核心断言：
自旋时车仍然沿 Nav2 意图的方向走并到达目标。

判据（全部通过才退出 0）：
  1. 底盘真的在转：真值 yaw 平均角速度 ≈ 命令值（排除"/cmd_spin 发了但没到底盘"）
  2. 旋转指令贯穿速度链：/cmd_vel_chassis_sim 的 angular.z ≈ 命令值
  3. 到达目标 XY 容差内（排除"自旋时方向链断了，车画圈到不了"）
  4. LIO 位移与真值位移的偏差有界（排除"Point-LIO 在旋转下漂飞但 Nav2 碰巧到点"）

坐标系说明（2026-08-28 修）：LIO 世界系（odom）与 Gazebo 世界系不一定对齐
（倒置安装下差约 90°，yaw 不可观）。判据 4 的位移对照先把两侧旋到同一坐标系
（旋转量取 /odom 的锁定 yaw，即 T_odom<-world）；接触判据只用 Gazebo 真值包络
（footprint_clearance），不依赖被测 LIO 轨迹；goal 保持 odom 系
语义（世界对称，判据不依赖方向）。旧实现跨系直接比，倒置下把正确的 3 m 位移
判成 ~4.2 m（√2 放大）假红。

边界（不要过度解读）：
  * 默认 2.0 rad/s（约 0.32 rev/s）只是**第一个可验证数据点**，不是实车小陀螺
    全速域的代表值；更高速率用 spin_rate 参数另行验证后才可下结论
  * 仿真里云台**随底盘一起转**（无对敌保持），传感器经历的是持续旋转——这是比
    实车（云台对敌、传感器近乎平移）**更严**的 LIO 工况；通过给出的是下界保证
  * gpu_lidar 无逐点时间戳、IMU 无噪声，LIO 精度结论仍限于仿真意义（见 README 边界节）

用法（需要 simulation_bringup 已在运行且 Nav2 lifecycle active）：

    ros2 run sentry_simulation verify_spin_nav --ros-args \
        -p use_sim_time:=true [-p spin_rate:=2.0]
"""

import math
import sys
import time

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped, Twist
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient
from rclpy.qos import qos_profile_sensor_data
from sentry_simulation import footprint_clearance
from sentry_simulation.ground_truth_guard import GroundTruthGuard
from std_msgs.msg import Float64

# 与 verify_nav_loop 相同的目标偏移与容差：odom 系 +x 方向 3 m（相对起点），
# 无障碍直线路径。goal 取**相对当前位置**（首跑时车在原点，行为与历史基线一致）；
# 若用绝对坐标，同会话重跑时车已停在目标附近，Nav2 无输出 -> cmd_vel_adapter 按
# 失效语义全零（连 /cmd_spin 的角速度也不再转发），判据会以"没自旋"假红
#（2026-08-28 实测）。
GOAL_DX = 3.0
GOAL_DY = 0.0
GOAL_XY_TOLERANCE = 0.35

# /cmd_spin 契约（NAVIGATION_INTERFACE §3.2）建议不低于 10 Hz；cmd_spin_bridge 的
# 重发频率也是 20 Hz。这里用同一频率，顺带覆盖"周期发布"语义。
SPIN_PUBLISH_HZ = 20.0

# 默认自旋角速度。2.0 rad/s ≈ 0.32 rev/s：足以让两级旋转恒等式接受连续增长的 ψ
# 检验（每帧 LIO 间隔约 11.5° 转角），又留出力控跟踪与判稳裕量。
DEFAULT_SPIN_RATE = 2.0

# 底盘角速度跟踪容差：力控是 P 控制器（kp_yaw=200 N·m·s，限幅 ±100 N·m），
# 稳态存在小误差；容差先放宽到 ±25%，以首次基线实测再收紧。
SPIN_RATE_TOLERANCE = 0.25

# LIO 位移 vs 真值位移的偏差上限。无自旋的长时程基线是 62.8 s 最大误差 0.127 m；
# 旋转下放宽到 0.50 m 作为首版门槛（约 3 m 行程的 17%），基线实测后再收紧。
# 超过它说明 LIO 在旋转下显著漂移——这正是本判据要抓的失效模式。
LIO_GT_DEVIATION_TOLERANCE = 0.50

# 自旋稳定等待：发 goal 前先转 RAMP_S，让力控转速进入稳态、LIO 跟上旋转，
# 避免"边起转边导航"把启动瞬态算进判据。
RAMP_S = 3.0

# 测量平均角速度时丢弃的头部样本数对应的时间（与 RAMP_S 重叠，双保险）。
RATE_MEASURE_SKIP_S = 2.0

NAV_TIMEOUT_S = 120.0      # 自旋下 MPPI 收敛可能变慢，比 nav_loop 的 90 s 放宽
SERVER_WAIT_S = 30.0
# 世界障碍与车体外包见 sentry_simulation/footprint_clearance.py（与 verify_nav_loop 一致）。


def _yaw_from_quaternion(q) -> float:
    return math.atan2(
        2.0 * (q.w * q.z + q.x * q.y),
        1.0 - 2.0 * (q.y * q.y + q.z * q.z),
    )


class SpinNavVerifier:
    """收集自旋 + 导航全程的位姿与命令样本。"""

    def __init__(self, node) -> None:
        self._node = node
        # (sim_time_s, x, y, yaw_unwrapped)：真值，用于角速度与位移对照。
        self._gt_samples: list[tuple[float, float, float, float]] = []
        self._gt_guard = GroundTruthGuard(node)
        # (sim_time_s, x, y)：LIO 侧 TF 采样（map->fake_yaw_base）。
        self._tf_samples: list[tuple[float, float, float]] = []
        self._chassis_cmd_samples: list[tuple[float, float, float]] = []
        self._cmd_vel_nonzero = 0
        self._cmd_vel_total = 0
        self._last_gt_yaw: float | None = None
        self._gt_yaw_accum = 0.0
        self._tf_failures = 0
        self._tf_failure_kinds: dict[str, int] = {}
        self._tf_failure_times: list[float] = []
        self._tf_first_ok_sim_s: float | None = None

        from tf2_ros import Buffer, TransformListener

        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, node)

        node.create_subscription(
            Odometry, "/sim/odometry_gt", self._on_ground_truth, qos_profile_sensor_data
        )
        # /odom 的 orientation.yaw 是 fake_yaw_base 的**锁定** yaw；锁定时刻底盘/云台
        # 均处零位，故它恰好等于 T_odom<-world 的旋转量（pose_adapter 语义）。倒置
        # 安装下两世界系差约 90°，位移对照与障碍净空都必须先统一坐标系。
        self._odom_yaw: float | None = None
        node.create_subscription(
            Odometry, "/odom", self._on_odom, qos_profile_sensor_data
        )
        node.create_subscription(
            Twist, "/cmd_vel_sim", self._on_cmd_vel, qos_profile_sensor_data
        )
        node.create_subscription(
            Twist,
            "/cmd_vel_chassis_sim",
            lambda msg: self._chassis_cmd_samples.append(
                (msg.linear.x, msg.linear.y, msg.angular.z)
            ),
            qos_profile_sensor_data,
        )

    def _on_ground_truth(self, msg: Odometry) -> None:
        self._gt_guard.observe(msg)
        yaw = _yaw_from_quaternion(msg.pose.pose.orientation)
        # 角速度和轨迹覆盖必须使用测量戳；一批延迟消息快速到达不能掩盖真值断档。
        stamp_s = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if self._last_gt_yaw is None:
            # 展开后的 yaw 仍须保留世界系初始方向：相对零角只能用于角增量，不能画车体外包。
            self._gt_yaw_accum = yaw
        else:
            delta = yaw - self._last_gt_yaw
            # 解缠绕：相邻样本角速度远小于 π（20 Hz 采样、目标 2 rad/s → 每步 ~0.1 rad）。
            while delta > math.pi:
                delta -= 2.0 * math.pi
            while delta < -math.pi:
                delta += 2.0 * math.pi
            self._gt_yaw_accum += delta
        self._last_gt_yaw = yaw
        pos = msg.pose.pose.position
        self._gt_samples.append((stamp_s, pos.x, pos.y, self._gt_yaw_accum))

    def _on_odom(self, msg: Odometry) -> None:
        self._odom_yaw = _yaw_from_quaternion(msg.pose.pose.orientation)

    def odom_world_yaw(self) -> float | None:
        """T_odom<-world 的旋转量（= /odom 锁定 yaw）；None 表示尚未收到 /odom。"""
        return self._odom_yaw

    def _on_cmd_vel(self, msg: Twist) -> None:
        self._cmd_vel_total += 1
        if math.hypot(msg.linear.x, msg.linear.y) > 1e-3:
            self._cmd_vel_nonzero += 1

    def sample_pose(self) -> bool:
        """采一次 map->fake_yaw_base；失败计数（TF 断流是旋转下的典型故障）。"""
        try:
            tf = self._tf_buffer.lookup_transform(
                "map", "fake_yaw_base", rclpy.time.Time()
            )
        except Exception as exc:  # noqa: BLE001 —— 异常类型本身就是诊断信息
            self._tf_failures += 1
            kind = type(exc).__name__
            self._tf_failure_kinds[kind] = self._tf_failure_kinds.get(kind, 0) + 1
            self._tf_failure_times.append(
                self._node.get_clock().now().nanoseconds * 1e-9
            )
            return False
        now_s = self._node.get_clock().now().nanoseconds * 1e-9
        if self._tf_first_ok_sim_s is None:
            self._tf_first_ok_sim_s = now_s
        now_s = self._node.get_clock().now().nanoseconds * 1e-9
        self._tf_samples.append(
            (now_s, tf.transform.translation.x, tf.transform.translation.y)
        )
        return True

    # ---- 供主流程查询的派生量 ----

    @property
    def gt_samples(self) -> list:
        return self._gt_samples

    @property
    def tf_samples(self) -> list:
        return self._tf_samples

    @property
    def tf_failure_count(self) -> int:
        return self._tf_failures

    @property
    def tf_failure_kinds(self) -> dict:
        return dict(self._tf_failure_kinds)

    def tf_failure_after_first_ok(self) -> int:
        """首次成功之后的失败数：>0 才是真正的运行中断流，而不是启动等待。"""
        if self._tf_first_ok_sim_s is None:
            return self._tf_failures
        return sum(1 for t in self._tf_failure_times if t > self._tf_first_ok_sim_s)

    def spin_rate_over(self, t_start: float, t_end: float) -> float | None:
        """[t_start, t_end] 窗口内的真值平均角速度（rad/s）。"""
        window = [s for s in self._gt_samples if t_start <= s[0] <= t_end]
        if len(window) < 2:
            return None
        dt = window[-1][0] - window[0][0]
        if dt <= 1e-6:
            return None
        return (window[-1][3] - window[0][3]) / dt

    def displacement_deviation(self) -> float | None:
        """LIO 位移矢量与真值位移矢量的偏差（m）。两侧都取各自首末样本差。

        真值位移先用 T_odom<-world 的旋转量旋到 odom 系再比（位移不经过平移
        分量）；跨系直接比在倒置安装下会把一个正确的 3 m 位移判成 ~4.2 m
        （√2 放大，2026-08-28 实测假红）。"""
        if len(self._tf_samples) < 2 or len(self._gt_samples) < 2:
            return None
        tf_dx = self._tf_samples[-1][1] - self._tf_samples[0][1]
        tf_dy = self._tf_samples[-1][2] - self._tf_samples[0][2]
        gt_dx = self._gt_samples[-1][1] - self._gt_samples[0][1]
        gt_dy = self._gt_samples[-1][2] - self._gt_samples[0][2]
        if self._odom_yaw is not None:
            yaw = self._odom_yaw
            cos_y, sin_y = math.cos(yaw), math.sin(yaw)
            gt_dx, gt_dy = cos_y * gt_dx - sin_y * gt_dy, sin_y * gt_dx + cos_y * gt_dy
        return math.hypot(tf_dx - gt_dx, tf_dy - gt_dy)

    def chassis_angular_median(self) -> float | None:
        if not self._chassis_cmd_samples:
            return None
        samples = sorted(s[2] for s in self._chassis_cmd_samples)
        return samples[len(samples) // 2]

    @property
    def cmd_vel_stats(self) -> tuple[int, int]:
        return self._cmd_vel_nonzero, self._cmd_vel_total

    def ground_truth_check(self) -> tuple[bool, str]:
        return self._gt_guard.check()


def main() -> int:
    rclpy.init()
    node = rclpy.create_node("verify_spin_nav")
    spin_rate = float(node.declare_parameter("spin_rate", DEFAULT_SPIN_RATE).value)
    nav_timeout_s = float(node.declare_parameter("nav_timeout_s", NAV_TIMEOUT_S).value)
    for name, value in (("spin_rate", spin_rate), ("nav_timeout_s", nav_timeout_s)):
        if not math.isfinite(value) or value <= 0.0:
            print(f"FAIL: {name} 必须是有限且 > 0 的数")
            node.destroy_node()
            rclpy.shutdown()
            return 2

    verifier = SpinNavVerifier(node)

    # /cmd_spin 的发布者就是本判据（与 verify_gimbal_decoupling 代发云台指令同模式：
    # 刺激源属于判据，不常驻 bringup）。Float64 无 header，adapter 用自己的时钟记
    # 到达时刻，所以这里用 node 定时器（use_sim_time 时为仿真时钟）保证 20 Hz 语义。
    spin_pub = node.create_publisher(Float64, "/cmd_spin", 10)
    spin_timer = node.create_timer(1.0 / SPIN_PUBLISH_HZ, lambda: spin_pub.publish(Float64(data=spin_rate)))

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

    print("waiting for map->fake_yaw_base TF...")
    deadline = time.time() + 20.0
    while not verifier.sample_pose() and time.time() < deadline:
        rclpy.spin_once(node, timeout_sec=0.5)
    if not verifier.tf_samples:
        print("FAIL: 20s 内查不到 map->fake_yaw_base；定位链未闭合")
        node.destroy_node()
        rclpy.shutdown()
        return 2

    # 先起转并稳定 RAMP_S（仿真时钟），再发导航 goal。⚠ 必须用仿真时钟而不是
    # wall 时钟：自旋下接触求解器负载大，实测 RTF 可降到 ~0.1×，wall 预算会把
    # 正常运行的导航误判为超时。
    print(f"ramping up spin to {spin_rate:.2f} rad/s ({RAMP_S:.0f}s sim time)...")
    ramp_deadline_sim = node.get_clock().now().nanoseconds * 1e-9 + RAMP_S
    while node.get_clock().now().nanoseconds * 1e-9 < ramp_deadline_sim:
        rclpy.spin_once(node, timeout_sec=0.1)
        verifier.sample_pose()

    t_nav_start = verifier.gt_samples[-1][0] if verifier.gt_samples else 0.0

    # goal 相对当前 odom 位姿（见 GOAL_DX 注释）：重跑不需要回出生点。
    start_tf = verifier.tf_samples[-1]
    goal_x = start_tf[1] + GOAL_DX
    goal_y = start_tf[2] + GOAL_DY

    goal = NavigateToPose.Goal()
    goal.pose = PoseStamped()
    goal.pose.header.frame_id = "map"
    goal.pose.header.stamp = node.get_clock().now().to_msg()
    goal.pose.pose.position.x = goal_x
    goal.pose.pose.position.y = goal_y
    goal.pose.pose.orientation.w = 1.0
    print(
        f"sending goal = ({goal_x:.2f}, {goal_y:.2f}) odom 系"
        f"（起点 ({start_tf[1]:+.2f}, {start_tf[2]:+.2f}) + 3m）while spinning..."
    )

    send_future = client.send_goal_async(goal)
    rclpy.spin_until_future_complete(node, send_future, timeout_sec=15.0)
    handle = send_future.result()
    if handle is None or not handle.accepted:
        print("FAIL: goal 被拒绝或发送超时")
        node.destroy_node()
        rclpy.shutdown()
        return 1

    result_future = handle.get_result_async()
    # 超时预算用仿真时钟：判的是"物理世界里多久没到点"，与 RTF 无关。
    # wall 上限只是防仿真崩溃/时钟停走时死循环（自旋下实测 RTF 可低至 ~0.1×，
    # 15 min wall 对 120 s sim 预算足够宽裕）。
    deadline_sim = node.get_clock().now().nanoseconds * 1e-9 + nav_timeout_s
    wall_deadline = time.time() + 15 * 60.0
    while not result_future.done():
        rclpy.spin_once(node, timeout_sec=0.2)
        verifier.sample_pose()
        if node.get_clock().now().nanoseconds * 1e-9 > deadline_sim:
            break
        if time.time() > wall_deadline:
            print(f"FAIL: wall 时钟安全上限（15 min）触发；仿真时钟可能已停走")
            node.destroy_node()
            rclpy.shutdown()
            return 2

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

    # 停自旋后收尾采样，拿到最终位姿。
    spin_timer.cancel()
    spin_pub.publish(Float64(data=0.0))
    for _ in range(20):
        rclpy.spin_once(node, timeout_sec=0.1)
        verifier.sample_pose()

    t_nav_end = verifier.gt_samples[-1][0] if verifier.gt_samples else t_nav_start
    final = verifier.tf_samples[-1]
    goal_dist = math.hypot(final[1] - goal_x, final[2] - goal_y)
    measured_rate = verifier.spin_rate_over(
        t_nav_start + RATE_MEASURE_SKIP_S, t_nav_end
    )
    deviation = verifier.displacement_deviation()
    chassis_wz = verifier.chassis_angular_median()
    nonzero, total = verifier.cmd_vel_stats
    # 接触用 Gazebo 真值（世界系，含底盘 yaw）判定：不能拿被测 LIO 的 TF 轨迹证明
    # "没撞"，旧实现那样做还丢了 odom 原点的平移。底盘在转，包络朝向随真值 yaw 变。
    odom_yaw = verifier.odom_world_yaw()
    worst_name, sampled_gap, interpolated_gap = footprint_clearance.min_clearance(
        [(x, y, yaw) for _, x, y, yaw in verifier.gt_samples])
    gt_sample_gap_s = footprint_clearance.max_sample_gap_s(
        [stamp for stamp, _, _, _ in verifier.gt_samples])

    gt_final = verifier.gt_samples[-1] if verifier.gt_samples else None
    total_yaw = verifier.gt_samples[-1][3] - verifier.gt_samples[0][3] if verifier.gt_samples else 0.0

    print()
    print(f"spin rate (cmd)       = {spin_rate:.3f} rad/s")
    if measured_rate is not None:
        rate_error = abs(measured_rate - spin_rate)
        print(
            f"spin rate (measured)  = {measured_rate:.3f} rad/s "
            f"(error {rate_error:.3f}, tolerance {SPIN_RATE_TOLERANCE * spin_rate:.3f})"
        )
    else:
        print("spin rate (measured)  = 无样本")
    print(f"total yaw turned      = {total_yaw:.2f} rad ({total_yaw / (2 * math.pi):.2f} rev)")
    print(f"final pose (TF)       = ({final[1]:+.3f}, {final[2]:+.3f})")
    if gt_final is not None:
        print(f"final pose (GT)       = ({gt_final[1]:+.3f}, {gt_final[2]:+.3f})")
    if odom_yaw is not None:
        print(
            f"T_odom<-world yaw    = {math.degrees(odom_yaw):+.1f} deg"
            "（位移对照已统一坐标系；接触只用真值）"
        )
    print(f"distance to goal      = {goal_dist:.3f} m  (tolerance {GOAL_XY_TOLERANCE})")
    if deviation is not None:
        print(
            f"LIO vs GT deviation   = {deviation:.3f} m "
            f"(tolerance {LIO_GT_DEVIATION_TOLERANCE})"
        )
    if chassis_wz is not None:
        print(f"chassis wz (median)   = {chassis_wz:+.3f} rad/s")
    print(f"cmd_vel_sim nonzero   = {nonzero} / {total}")
    print(f"TF lookups             = {len(verifier.tf_samples)} ok, {verifier.tf_failure_count} failed")
    if verifier.tf_failure_kinds:
        print(
            f"TF failure kinds       = {verifier.tf_failure_kinds} "
            f"(其中首次成功之后 {verifier.tf_failure_after_first_ok()} 次)"
        )
    if worst_name is None:
        print("footprint gap         = 无真值样本，无法计算")
    else:
        print(
            f"footprint gap         = {worst_name}：采样最小 {sampled_gap:.3f} m，"
            f"插值下界 {interpolated_gap:.3f} m（须 > 0）"
        )
    print(f"gt sample gap         = {gt_sample_gap_s:.3f} s（上限 {footprint_clearance.MAX_SAMPLE_GAP_S}）")
    print(f"action status         = {action_status if action_status is not None else 'timeout'}")

    print("接触范围：仅真值采样及线性插值轨迹；不证明采样之间的真实物理运动无碰撞。")

    failures = []

    gt_ok, gt_why = verifier.ground_truth_check()
    if not gt_ok:
        # 真值断流会让角速度与位移对照失真，必须显式失败而不是静默用旧值。
        failures.append(f"真值对照不可用：{gt_why}")

    # 判据 1：底盘真的在转。
    if measured_rate is None:
        failures.append("无法从 /sim/odometry_gt 计算角速度：样本不足或真值断流。")
    elif abs(measured_rate - spin_rate) > SPIN_RATE_TOLERANCE * spin_rate:
        failures.append(
            f"底盘平均角速度 {measured_rate:.3f} rad/s 偏离命令 {spin_rate:.3f} 超过 "
            f"{100 * SPIN_RATE_TOLERANCE:.0f}%。/cmd_spin 可能没贯穿速度链"
            "（检查 cmd_vel_adapter 的 cmd_spin 订阅与 sim_chassis_executor 的透传）。"
        )

    # 判据 2：旋转指令贯穿速度链（executor 输出的 angular.z ≈ 命令值）。
    if chassis_wz is None:
        failures.append("/cmd_vel_chassis_sim 上没有任何消息；executor 没在发。")
    elif abs(chassis_wz - spin_rate) > SPIN_RATE_TOLERANCE * spin_rate:
        failures.append(
            f"executor 输出 angular.z 中位数 {chassis_wz:.3f} 偏离命令 {spin_rate:.3f}；"
            " /cmd_spin 在速度链中段丢失或被改写。"
        )

    # 判据 3：自旋下导航仍然到点（两级旋转恒等式的端到端断言）。
    if timed_out:
        failures.append("NavigateToPose 超时，已主动取消 goal。")
    elif action_status != GoalStatus.STATUS_SUCCEEDED:
        failures.append(f"NavigateToPose 未成功，action status={action_status}。")
    if goal_dist > GOAL_XY_TOLERANCE:
        failures.append(
            f"未到达目标（距 {goal_dist:.3f} m > {GOAL_XY_TOLERANCE}）。"
            " 自旋下方向链断裂的典型症状：cmd_vel_adapter 的 R(θ)ᵀ 符号或时序错误"
            "会让车画圈而不是前进。"
        )

    # 判据 4：LIO 在旋转下没有显著漂移（本判据的核心新增维度）。
    if deviation is None:
        failures.append("LIO/真值位移对照样本不足。")
    elif deviation > LIO_GT_DEVIATION_TOLERANCE:
        failures.append(
            f"LIO 位移与真值位移偏差 {deviation:.3f} m 超过 {LIO_GT_DEVIATION_TOLERANCE}。"
            " Point-LIO 在持续旋转下显著漂移——这正是本判据要抓的失效模式，"
            " 先查 /localization/status 的 health 与发散检测日志。"
        )

    # 速度链活性：自旋下 Nav2 输出必须非零过。
    if total == 0:
        failures.append("/cmd_vel_sim 上一条消息都没有；cmd_vel_adapter 没在发。")
    elif nonzero == 0:
        failures.append("cmd_vel_sim 全程零速：TF 在旋转下不可用会让 adapter 按失效语义归零。")

    # 接触（与 verify_nav_loop 同判据）：真值包络到世界箱体的插值最小间隙必须 > 0。
    # 真值缺失或有缺口时同样不能通过（本判据沿用"真值不可用即失败"的约定）。
    if worst_name is None:
        failures.append("没有真值样本，接触判据无法判定。")
    elif gt_sample_gap_s > footprint_clearance.MAX_SAMPLE_GAP_S:
        failures.append(
            f"真值样本最大间隔 {gt_sample_gap_s:.3f} s > {footprint_clearance.MAX_SAMPLE_GAP_S} s，"
            "中间轨迹未被观测，接触判据无法判定。"
        )
    elif interpolated_gap <= 0.0:
        failures.append(
            f"车体外包与 {worst_name} 的插值最小间隙 {interpolated_gap:.3f} m <= 0"
            f"（采样最小 {sampled_gap:.3f} m）。"
        )

    node.destroy_node()
    rclpy.shutdown()

    if failures:
        print()
        for item in failures:
            print(f"FAIL: {item}")
        return 1

    print()
    print(
        "PASS: 底盘按命令自旋、旋转指令贯穿速度链、自旋下导航到点、"
        "且 LIO 位移与真值一致。"
    )
    return 0


if __name__ == "__main__":
    sys.exit(main())
