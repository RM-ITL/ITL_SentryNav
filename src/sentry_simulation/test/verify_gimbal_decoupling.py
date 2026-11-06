#!/usr/bin/env python3
"""真实 Ignition 云台 30° 下验证 TF、两级速度旋转、运动方向和超时停车。"""

import math
import statistics
import sys
import time
from dataclasses import dataclass

import rclpy
from sentry_simulation.command_rate import CommandRate
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState
from sentry_interfaces.msg import TfContractStatus
from sentry_simulation.ground_truth_guard import GroundTruthGuard
from sentry_simulation.odom_world_transform import derive_odom_from_world
from std_msgs.msg import Float64
from tf2_ros import Buffer, TransformListener


READY_TIMEOUT_S = 70.0
SETTLE_S = 4.0
GIMBAL_YAW = math.radians(30.0)
MAX_LIO_DIRECTION_ERROR_DEG = 12.0
# 尺度门限。修好 acc_norm 后三次实测 0.998 / 0.993 / 0.999，取 ±15% 留噪声余量。
MIN_LIO_SCALE = 0.85
MAX_LIO_SCALE = 1.15
COMMAND_VX = 0.4
COMMAND_DURATION_S = 1.5
COMMAND_RATE_HZ = 30.0
GIMBAL_RETURN_RATE_RAD_S = math.radians(6.0)
GIMBAL_RAMP_INTERVAL_S = 0.1


@dataclass(frozen=True)
class Pose2:
    x: float
    y: float


def _yaw_from_quaternion(q) -> float:
    return math.atan2(
        2.0 * (q.w * q.z + q.x * q.y),
        1.0 - 2.0 * (q.y * q.y + q.z * q.z),
    )


def _median_xy(samples: list[Twist]) -> tuple[float, float]:
    return (
        statistics.median(msg.linear.x for msg in samples),
        statistics.median(msg.linear.y for msg in samples),
    )


def _near_zero(msg: Twist, tolerance: float = 1e-4) -> bool:
    return math.hypot(msg.linear.x, msg.linear.y) <= tolerance and abs(msg.angular.z) <= tolerance


class GimbalVerifier:
    def __init__(self, node) -> None:
        self.node = node
        self.joint_yaw = None
        self.gt = None
        self.gt_yaw = None
        self.odom = None
        self.odom_yaw = None
        self.tf_yaw = None
        self.frame_status = None
        self.capture = False
        # cleanup 只允许保持最后一个已发布目标角；不能把正常判据的 finally 变成
        # “30° -> 0°”阶跃压力测试（倒置 preset 下已实测会永久破坏 LIO yaw）。
        self.last_commanded_yaw = 0.0
        self.adapter_samples: list[Twist] = []
        self.executor_samples: list[Twist] = []
        self.gt_guard = GroundTruthGuard(node)

        self.gimbal_pub = node.create_publisher(Float64, "/sim/gimbal_yaw_cmd", 10)
        self.cmd_pub = node.create_publisher(Twist, "/cmd_vel_nav2_result", 10)
        node.create_subscription(
            JointState, "/sim/joint_states", self._on_joint, qos_profile_sensor_data
        )
        node.create_subscription(
            Odometry, "/sim/odometry_gt", self._on_gt, qos_profile_sensor_data
        )
        node.create_subscription(Odometry, "/odom", self._on_odom, qos_profile_sensor_data)
        node.create_subscription(Twist, "/cmd_vel_sim", self._on_adapter, 10)
        node.create_subscription(Twist, "/cmd_vel_chassis_sim", self._on_executor, 10)
        node.create_subscription(
            TfContractStatus,
            "/sentry_frame_adapter/status",
            lambda msg: setattr(self, "frame_status", msg),
            10,
        )

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, node)

    def _on_joint(self, msg: JointState) -> None:
        for name, position in zip(msg.name, msg.position):
            if name == "chassis_to_big_yaw" or name.endswith("::chassis_to_big_yaw"):
                self.joint_yaw = position
                return

    def _on_gt(self, msg: Odometry) -> None:
        # 尺度判据以真值位移为分母；bridge 断开后的 transient_local 陈旧缓存会让
        # 分母趋零、比值失真，而且不报错。先过守卫。
        self.gt_guard.observe(msg)
        self.gt = Pose2(msg.pose.pose.position.x, msg.pose.pose.position.y)
        self.gt_yaw = _yaw_from_quaternion(msg.pose.pose.orientation)

    def _on_odom(self, msg: Odometry) -> None:
        self.odom = Pose2(msg.pose.pose.position.x, msg.pose.pose.position.y)
        self.odom_yaw = _yaw_from_quaternion(msg.pose.pose.orientation)

    def _on_adapter(self, msg: Twist) -> None:
        if self.capture:
            self.adapter_samples.append(msg)

    def _on_executor(self, msg: Twist) -> None:
        if self.capture:
            self.executor_samples.append(msg)

    def _update_tf(self) -> None:
        try:
            transform = self.tf_buffer.lookup_transform(
                "fake_yaw_base", "big_yaw_link", rclpy.time.Time()
            )
        except Exception:
            return
        self.tf_yaw = _yaw_from_quaternion(transform.transform.rotation)

    def _publish(self, yaw: float, cmd: tuple[float, float] | None) -> None:
        self.last_commanded_yaw = yaw
        yaw_msg = Float64()
        yaw_msg.data = yaw
        self.gimbal_pub.publish(yaw_msg)
        if cmd is not None:
            twist = Twist()
            twist.linear.x, twist.linear.y = cmd
            self.cmd_pub.publish(twist)

    def spin_for(
        self, duration_s: float, yaw: float, cmd: tuple[float, float] | None = None
    ) -> None:
        if not hasattr(self, "command_rate"):
            self.command_rate = CommandRate(COMMAND_RATE_HZ)
        period = 1.0 / COMMAND_RATE_HZ
        deadline = time.monotonic() + duration_s
        while time.monotonic() < deadline:
            if self.command_rate.due(time.monotonic()):
                self._publish(yaw, cmd)
            rclpy.spin_once(self.node, timeout_sec=period)
            self._update_tf()

    def stop_chassis_and_return_gimbal_slowly(self) -> None:
        """底盘持续零速，并以不超过 6°/s 的目标斜坡把云台安全回零。"""
        start_yaw = self.last_commanded_yaw
        max_step = GIMBAL_RETURN_RATE_RAD_S * GIMBAL_RAMP_INTERVAL_S
        ramp_steps = max(1, math.ceil(abs(start_yaw) / max_step))
        for index in range(1, ramp_steps + 1):
            target = start_yaw * (1.0 - index / ramp_steps)
            self.spin_for(
                GIMBAL_RAMP_INTERVAL_S,
                yaw=target,
                cmd=(0.0, 0.0),
            )

    def wait_ready(self) -> bool:
        deadline = time.monotonic() + READY_TIMEOUT_S
        next_report = 0.0
        while time.monotonic() < deadline:
            self.spin_for(0.1, yaw=0.0, cmd=(0.0, 0.0))
            ready = (
                self.joint_yaw is not None
                and self.gt is not None
                and self.odom is not None
                and self.tf_yaw is not None
            )
            if ready:
                self.spin_for(SETTLE_S, yaw=0.0, cmd=(0.0, 0.0))
                return True
            if time.monotonic() >= next_report:
                print(
                    "等待输入："
                    f"joint={'有' if self.joint_yaw is not None else '无'}，"
                    f"GT={'有' if self.gt else '无'}，odom={'有' if self.odom else '无'}，"
                    f"TF={'有' if self.tf_yaw is not None else '无'}"
                )
                next_report = time.monotonic() + 5.0
        return False

    def wait_gimbal(self) -> bool:
        # JointPositionController 的模型速度上限很大，直接阶跃会让雷达瞬间跳 30°，
        # 这不是实车云台运动，也会把 Point-LIO 的短时跟踪能力混入坐标判据。
        # 以 6 deg/s 匀速扫过去，再检查停稳后的 TF 与关节真值。
        ramp_steps = 50
        for index in range(1, ramp_steps + 1):
            target = GIMBAL_YAW * index / ramp_steps
            self.spin_for(0.1, yaw=target, cmd=(0.0, 0.0))

        deadline = time.monotonic() + 20.0
        stable_since = None
        while time.monotonic() < deadline:
            self.spin_for(0.1, yaw=GIMBAL_YAW, cmd=(0.0, 0.0))
            joint_ok = self.joint_yaw is not None and abs(self.joint_yaw - GIMBAL_YAW) < 0.03
            tf_ok = self.tf_yaw is not None and abs(self.tf_yaw - GIMBAL_YAW) < 0.08
            if joint_ok and tf_ok:
                stable_since = stable_since or time.monotonic()
                if time.monotonic() - stable_since >= 1.0:
                    return True
            else:
                stable_since = None
        return False


def main() -> int:
    rclpy.init()
    node = rclpy.create_node("verify_gimbal_decoupling")
    verifier = GimbalVerifier(node)
    failures: list[str] = []

    try:
        if not verifier.wait_ready():
            print("FAIL: gimbal_probe_bringup 未就绪")
            return 2
        if not verifier.wait_gimbal():
            print(
                "FAIL: 云台或定位 TF 未稳定到 30°："
                f"joint={verifier.joint_yaw}, tf={verifier.tf_yaw}"
            )
            return 1

        gimbal_settle_start = verifier.odom
        verifier.spin_for(5.0, yaw=GIMBAL_YAW, cmd=(0.0, 0.0))
        gimbal_settle_end = verifier.odom
        if gimbal_settle_start is None or gimbal_settle_end is None:
            gimbal_settle_distance = float("nan")
            failures.append("云台到位后的静置段缺 /odom")
        else:
            gimbal_settle_distance = math.hypot(
                gimbal_settle_end.x - gimbal_settle_start.x,
                gimbal_settle_end.y - gimbal_settle_start.y,
            )
            if gimbal_settle_distance > 0.20:
                failures.append(
                    f"云台到位后静置 5 s，LIO /odom 仍漂移 {gimbal_settle_distance:.3f} m"
                )

        start_gt = verifier.gt
        start_gt_yaw = verifier.gt_yaw
        start_odom = verifier.odom
        start_odom_yaw = verifier.odom_yaw
        t_odom_world = None
        verifier.adapter_samples.clear()
        verifier.executor_samples.clear()
        verifier.capture = True
        verifier.spin_for(COMMAND_DURATION_S, yaw=GIMBAL_YAW, cmd=(COMMAND_VX, 0.0))
        verifier.capture = False

        if not verifier.adapter_samples or not verifier.executor_samples:
            failures.append("运动段没有完整速度输出")
            adapter_xy = executor_xy = (float("nan"), float("nan"))
        else:
            adapter_xy = _median_xy(verifier.adapter_samples)
            executor_xy = _median_xy(verifier.executor_samples)
            expected_adapter = (
                COMMAND_VX * math.cos(GIMBAL_YAW),
                -COMMAND_VX * math.sin(GIMBAL_YAW),
            )
            if math.dist(adapter_xy, expected_adapter) > 0.04:
                failures.append("cmd_vel_adapter 的非零 yaw 旋转方向/尺度错误")
            if math.dist(executor_xy, (COMMAND_VX, 0.0)) > 0.04:
                failures.append("两级旋转没有在真实关节角下抵消")

        # 停止发布命令；继续维持云台目标，等待 adapter 与 executor 各自超时归零。
        verifier.adapter_samples.clear()
        verifier.executor_samples.clear()
        verifier.capture = True
        verifier.spin_for(1.0, yaw=GIMBAL_YAW, cmd=None)
        verifier.capture = False
        final_gt = verifier.gt
        final_odom = verifier.odom

        adapter_zero = bool(verifier.adapter_samples) and all(
            _near_zero(msg) for msg in verifier.adapter_samples[-10:]
        )
        executor_zero = bool(verifier.executor_samples) and all(
            _near_zero(msg) for msg in verifier.executor_samples[-10:]
        )
        if not adapter_zero or not executor_zero:
            failures.append("命令停止 1 s 后速度链未稳定归零")
        if (
            verifier.frame_status is None
            or verifier.frame_status.healthy
            or verifier.frame_status.diagnostic != "cmd_vel_stale"
        ):
            diagnostic = getattr(verifier.frame_status, "diagnostic", "无消息")
            failures.append(f"超时状态不是 cmd_vel_stale（{diagnostic}）")

        if None in (start_gt, final_gt, start_odom, final_odom):
            failures.append("运动段位姿源丢失")
            gt_delta = odom_delta = (float("nan"), float("nan"))
            lio_direction_error_deg = float("nan")
        else:
            gt_delta = (final_gt.x - start_gt.x, final_gt.y - start_gt.y)
            odom_delta = (final_odom.x - start_odom.x, final_odom.y - start_odom.y)
            if gt_delta[0] < 0.45 or abs(gt_delta[1]) > 0.10:
                failures.append("Gazebo 真值没有沿固定底盘的世界 +x 运动")
            # 本判据只用 /odom 交叉检查运动方向。非零云台会改变扫描图样，仿真
            # Point-LIO 的位移尺度属于定位精度问题，不应被速度坐标解耦判据掩盖。
            #
            # ⚠ 不能跨系直接比向量（2026-08-28 修，倒置安装暴露）：LIO 世界系与
            # Gazebo 世界系差一个常量旋转（倒置下约 90°：重力反平行时对齐 gauge
            # 退化为单参数族，当前 Rx(π) 选择与安装外参组合的结果；legacy 的
            # 对齐只是 roll-only 安装的巧合），
            # gt_delta 在世界系而 odom_delta 在 odom 系，直接比夹角毫无意义。正确
            # 做法：用运动起点（车静止）的同刻位姿对解 T_odom<-world（fake_yaw_base
            # 的 yaw 被 pose_adapter 锁定、底盘不旋转，被旋转在整段运动中为常量），
            # 把 odom 位移旋回世界系后再与真值位移比夹角。
            odom_mag = math.hypot(*odom_delta)
            gt_mag = math.hypot(*gt_delta)
            if None not in (start_gt_yaw, start_odom_yaw):
                t_odom_world = derive_odom_from_world(
                    (start_gt.x, start_gt.y, start_gt_yaw),
                    (start_odom.x, start_odom.y, start_odom_yaw),
                )
                inv_yaw = -t_odom_world[0]
                cos_w, sin_w = math.cos(inv_yaw), math.sin(inv_yaw)
                odom_in_world = (
                    cos_w * odom_delta[0] - sin_w * odom_delta[1],
                    sin_w * odom_delta[0] + cos_w * odom_delta[1],
                )
            else:
                # 缺 yaw 信息时退回 legacy 的"odom ≈ world"假设（并在输出里可见）。
                odom_in_world = odom_delta
            if odom_mag > 1e-6 and gt_mag > 1e-6:
                dot = odom_in_world[0] * gt_delta[0] + odom_in_world[1] * gt_delta[1]
                cross = abs(
                    odom_in_world[0] * gt_delta[1] - odom_in_world[1] * gt_delta[0]
                )
                lio_direction_error_deg = math.degrees(math.atan2(cross, dot))
            else:
                # 任一位移为零则方向不可判，按最坏处理（下游尺度判据也会拦）。
                lio_direction_error_deg = 180.0
            if (
                odom_mag < 0.10
                or lio_direction_error_deg > MAX_LIO_DIRECTION_ERROR_DEG
            ):
                failures.append(
                    "LIO /odom 运动方向与真值不一致"
                    f"（误差 {lio_direction_error_deg:.2f}°）"
                )

        gt_distance = math.hypot(*gt_delta)
        odom_distance = math.hypot(*odom_delta)
        lio_scale_ratio = (
            odom_distance / gt_distance if gt_distance > 1e-6 else float("nan")
        )
        # 2026-08-08 起这条从"仅 WARN"升级为硬判据。
        # 此前它只警告，因为尺度异常（实测 1.59/2.58/43.94/23.56/22.60 倍）原因未知，
        # 不想让一个未定位的问题挡住坐标解耦判据。现在根因已定位并修复
        # （point_lio_mid360_simulation.yaml 的 acc_norm 从 1.0 改为 9.81：Ignition IMU
        # 输出 m/s² 而配置按 g 解释，Point-LIO 的 acc * G_m_s2 / acc_norm 把加速度放大
        # 了 9.81 倍），三次复现为 0.998/0.993/0.999，所以必须锁住防回归。
        if math.isfinite(lio_scale_ratio) and not (
            MIN_LIO_SCALE <= lio_scale_ratio <= MAX_LIO_SCALE
        ):
            failures.append(
                f"非零云台下 LIO 位移尺度是真值的 {lio_scale_ratio:.3f} 倍，"
                f"超出 [{MIN_LIO_SCALE}, {MAX_LIO_SCALE}]"
                "（首查 point_lio 仿真 profile 的 acc_norm 与 IMU 实际单位是否匹配）"
            )

        # 再观察 0.5 s，确认物理车确实停住，而不是仅话题最后一帧为零。
        stop_start = verifier.gt
        verifier.spin_for(0.5, yaw=GIMBAL_YAW, cmd=None)
        stop_end = verifier.gt
        if stop_start is None or stop_end is None:
            failures.append("停车观察段缺 Gazebo 真值")
            stop_distance = float("nan")
        else:
            stop_distance = math.hypot(stop_end.x - stop_start.x, stop_end.y - stop_start.y)
            if stop_distance > 0.03:
                failures.append(f"速度归零后物理车仍移动 {stop_distance:.3f} m")

        print(f"joint yaw          = {math.degrees(verifier.joint_yaw):+.2f} deg")
        print(f"TF yaw             = {math.degrees(verifier.tf_yaw):+.2f} deg")
        print(f"gimbal settle drift= {gimbal_settle_distance:.3f} m / 5 s")
        print(f"adapter median     = ({adapter_xy[0]:+.3f}, {adapter_xy[1]:+.3f})")
        print(f"executor median    = ({executor_xy[0]:+.3f}, {executor_xy[1]:+.3f})")
        print(f"Gazebo GT delta    = ({gt_delta[0]:+.3f}, {gt_delta[1]:+.3f}) m")
        print(f"LIO odom delta     = ({odom_delta[0]:+.3f}, {odom_delta[1]:+.3f}) m")
        if t_odom_world is not None:
            print(
                f"T_odom<-world      = yaw {math.degrees(t_odom_world[0]):+.1f} deg"
                "（odom 位移已旋回世界系再比方向）"
            )
        print(
            f"LIO direction error= {lio_direction_error_deg:.3f} deg"
            f"  (max {MAX_LIO_DIRECTION_ERROR_DEG})"
        )
        print(
            f"LIO / GT distance  = {lio_scale_ratio:.3f}"
            f"  (allow [{MIN_LIO_SCALE}, {MAX_LIO_SCALE}])"
        )
        print(
            f"timeout zero       = adapter:{adapter_zero}, executor:{executor_zero}, "
            f"stop_distance={stop_distance:.4f} m"
        )
        print(f"ground truth       = {verifier.gt_guard.describe()}")

        # 真值不新鲜时，上面所有以真值为分母/基准的判据都不可信 —— 必须显式失败，
        # 不能因为"读到了值"就当成通过。
        gt_ok, gt_why = verifier.gt_guard.check()
        if not gt_ok:
            failures.append(gt_why)

        if failures:
            print("FAIL: 非零云台端到端判据未通过：")
            for failure in failures:
                print(f"  - {failure}")
            return 1

        print("PASS: 真实云台 30° 下 TF、两级旋转、运动方向与超时停车全部成立")
        return 0
    finally:
        # 底盘全程显式零速；云台从最后目标按 6°/s 目标斜坡回零，绝不能在正常判据
        # cleanup 中注入已知会损坏 LIO yaw 的目标阶跃。阶跃回零只能在独立压力实验、
        # fresh 会话中显式执行。
        verifier.stop_chassis_and_return_gimbal_slowly()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    sys.exit(main())
