#!/usr/bin/env python3
# pyright: reportMissingImports=false, reportAttributeAccessIssue=false, reportOptionalMemberAccess=false

"""验证 safety gate 真的能拦住速度，并且拦的是**物理运动**而不只是话题内容。

它是四路 health/status 的第一个消费者判据。此前那四路话题全仓零订阅，健康信号不参与
任何速度决策 —— 本脚本存在的意义就是把"健康变差 => 车停下"变成可执行判据。

判据设计的三个要点：

1. **必须看 Gazebo 真值，不能只看话题。** 门输出零速但执行器仍在吃上游话题（绕过门）
   是一种真实的接线错误，只检查 /cmd_vel_safe_sim 的内容抓不到它。

2. **故障必须"不破坏 TF"，否则归因不成立。** 第一版用 SIGKILL pose_adapter 注入，
   看起来通过了，但实测发现**把门关掉（enabled:=false）后车照样不动** —— 因为杀
   pose_adapter 同时打断了 fake_yaw_base->big_yaw_link，cmd_vel_adapter 按失效语义
   自己就输出零速了。那种注入下"车停住"分不清是门拦的还是 adapter 拦的。
   现在改用 `gate_require_bridge:=true`：仿真没有 sentry_bridge，门因缺该源而拒绝，
   而定位链完好、TF 正常、adapter 照常输出非零速度。

3. **必须断言 adapter 仍在输出非零速度。** 这是上一条的可执行形式：只有当门的输入
   非零、输出为零、物理车静止三者同时成立，才证明是门拦住的。

用法：
    # 阶段 1（默认配置，门应放行）
    ros2 launch sentry_simulation simulation_bringup.launch.py
    ros2 run sentry_simulation verify_safety_gate

    # 阶段 2（隔离注入，门应拒绝且车停住）
    ros2 launch sentry_simulation simulation_bringup.launch.py gate_require_bridge:=true
    ros2 run sentry_simulation verify_safety_gate

脚本自动识别当前处于哪个阶段（读 /safety_gate/status 的诊断），两阶段都要跑。
这是两个独立启动的放行/阻断对照，不能证明行驶中故障后的停车过程。
同一会话的运动→故障→停止→恢复由 verify_safety_gate_transition 单独验证。
"""

import math
import sys
import time

import rclpy
from sentry_simulation.command_rate import CommandRate
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data
from sentry_interfaces.msg import SensorHealth
from sentry_simulation.ground_truth_guard import GroundTruthGuard
from sentry_simulation.gate_window import stable_gate_status

READY_TIMEOUT_S = 90.0
COMMAND_RATE_HZ = 30.0
DRIVE_S = 1.5
SETTLE_S = 1.0
# 门的 recovery_hold_s 默认 0.5 s；等待时间要明显大于它，否则会把"还在保持期"读成"拒绝"。
GATE_REACT_S = 2.5
MOVE_TOLERANCE_M = 0.03


class GateVerifier:
    def __init__(self, node) -> None:
        self.node = node
        self.gt = None
        self.gate_status = None
        self.gate_out: list[Twist] = []
        self.capture = False
        self.drive_statuses = []
        self.drive_end = 0.

        self.gate_in: list[Twist] = []
        self.gt_guard = GroundTruthGuard(node)

        self.cmd_pub = node.create_publisher(Twist, "/cmd_vel_nav2_result", 10)
        node.create_subscription(
            Odometry, "/sim/odometry_gt", self._on_gt, qos_profile_sensor_data
        )
        # 门的输入与输出都要采：只有"输入非零 + 输出为零 + 车静止"三者同时成立，
        # 才能把车停住归因到门，而不是归因到更上游的 adapter 自己失效归零。
        node.create_subscription(Twist, "/cmd_vel_sim", self._on_gate_in, 10)
        node.create_subscription(Twist, "/cmd_vel_safe_sim", self._on_gate_out, 10)
        node.create_subscription(
            SensorHealth,
            "/safety_gate/status",
            self._on_status,
            10,
        )

    def _on_status(self, msg):
        self.gate_status = msg
        if self.capture:
            self.drive_statuses.append((time.monotonic(), msg.healthy and not msg.degraded, msg.diagnostic))

    def _on_gt(self, msg: Odometry) -> None:
        # ⚠ 本判据对陈旧真值**最敏感**：阶段 2 断言"真值位移 = 0"，而 bridge 断开后的
        # transient_local 陈旧缓存天然满足这条 —— 会把"根本没收到真值"读成"车停住了"，
        # 静默通过。守卫是这条判据成立的前提，不是装饰。
        self.gt_guard.observe(msg)
        self.gt = (msg.pose.pose.position.x, msg.pose.pose.position.y)

    def _on_gate_in(self, msg: Twist) -> None:
        if self.capture:
            self.gate_in.append(msg)

    def _on_gate_out(self, msg: Twist) -> None:
        if self.capture:
            self.gate_out.append(msg)

    def spin_for(self, duration_s: float, cmd: tuple[float, float] | None) -> None:
        if not hasattr(self, "command_rate"):
            self.command_rate = CommandRate(COMMAND_RATE_HZ)
        period = 1.0 / COMMAND_RATE_HZ
        deadline = time.monotonic() + duration_s
        while time.monotonic() < deadline:
            if cmd is not None and self.command_rate.due(time.monotonic()):
                twist = Twist()
                twist.linear.x, twist.linear.y = cmd
                self.cmd_pub.publish(twist)
            rclpy.spin_once(self.node, timeout_sec=period)

    def wait_ready(self) -> bool:
        deadline = time.monotonic() + READY_TIMEOUT_S
        next_report = 0.0
        while time.monotonic() < deadline:
            self.spin_for(0.1, (0.0, 0.0))
            if self.gt is not None and self.gate_status is not None:
                return True
            if time.monotonic() >= next_report:
                print(
                    f"等待输入：GT={'有' if self.gt else '无'}，"
                    f"gate status={'有' if self.gate_status else '无'}"
                )
                next_report = time.monotonic() + 5.0
        return False

    def drive_and_measure(self, cmd: tuple[float, float]) -> tuple[float, float, float]:
        """发一段速度，返回 (Gazebo 真值位移, 门输入峰值, 门输出峰值)。"""
        start = self.gt
        self.gate_in.clear()
        self.gate_out.clear()
        self.drive_statuses.clear()
        self.capture = True
        self.spin_for(DRIVE_S, cmd)
        self.drive_end = time.monotonic()
        self.capture = False
        self.spin_for(SETTLE_S, None)
        end = self.gt
        if start is None or end is None:
            return float("nan"), float("nan"), float("nan")
        moved = math.hypot(end[0] - start[0], end[1] - start[1])
        peak = lambda samples: max(  # noqa: E731
            (math.hypot(m.linear.x, m.linear.y) for m in samples), default=0.0
        )
        return moved, peak(self.gate_in), peak(self.gate_out)


def main() -> int:
    rclpy.init()
    node = rclpy.create_node("verify_safety_gate")
    verifier = GateVerifier(node)
    failures: list[str] = []

    try:
        if not verifier.wait_ready():
            print("FAIL: 需要先启动 simulation_bringup.launch.py 并等定位链就绪")
            return 2

        verifier.spin_for(GATE_REACT_S, (0.0, 0.0))
        moved, peak_in, peak_out = verifier.drive_and_measure((0.4, 0.0))
        print(f"  command rate = {verifier.command_rate.describe()}")
        try:
            status = stable_gate_status(verifier.drive_statuses, verifier.drive_end)
        except ValueError as error:
            print(f"INVALID: {error}")
            return 2
        bypassed = status.diagnostic.startswith("disabled_bypass")
        injected = "bridge:" in status.diagnostic
        print(
            f"gate healthy={status.healthy}  diagnostic={status.diagnostic}\n"
            f"  门输入峰值 = {peak_in:.3f} m/s\n"
            f"  门输出峰值 = {peak_out:.3f} m/s\n"
            f"  真值位移   = {moved:.3f} m"
        )

        print(f"  ground truth = {verifier.gt_guard.describe()}")

        # 真值新鲜度是本判据的前提，必须最先判。阶段 2 的"位移 = 0"在真值断流时
        # 恒成立，不校验就是把最关键的一条断言变成恒真装饰。
        gt_ok, gt_why = verifier.gt_guard.check()
        if not gt_ok:
            failures.append(gt_why)

        # 门的输入必须非零，否则整个判据无从归因：车不动可能只是因为上游没发速度。
        if not peak_in > 0.2:
            failures.append(
                f"门的输入速度峰值只有 {peak_in:.3f} m/s —— 上游没在发速度，"
                "本判据无法归因（检查 Nav2 lifecycle 与 cmd_vel_adapter 的 TF）"
            )

        if bypassed:
            print("\n阶段：enabled:=false 旁通（对照实验）")
            if not status.healthy:
                failures.append("旁通模式下状态应报 healthy=true")
            if not moved > 0.2:
                failures.append(f"旁通模式下车却没动（位移 {moved:.3f} m）")
        elif injected:
            print("\n阶段：gate_require_bridge:=true 隔离注入 —— 门应拒绝且车停住")
            if status.healthy:
                failures.append("缺 bridge 源，门却仍在放行（fail open）")
            if "bridge:no_data" not in status.diagnostic:
                failures.append(f"诊断没有点出 bridge:no_data（{status.diagnostic}）")
            if peak_out > 1e-6:
                failures.append(f"门输出未归零（峰值 {peak_out:.4f} m/s）")
            # 最关键的一条：物理车必须停住。只看话题抓不到"执行器绕过门"这种接线错误。
            if moved > MOVE_TOLERANCE_M:
                failures.append(
                    f"门已拒绝但物理车仍移动 {moved:.3f} m —— 速度绕过了门"
                )
        else:
            print("\n阶段：默认配置 —— 门应放行且车真的动")
            if not status.healthy:
                failures.append(f"健康基线下门却在拒绝（{status.diagnostic}）")
            if status.diagnostic != "ok":
                failures.append(f"健康基线下诊断应为 ok，实为 {status.diagnostic}")
            if not moved > 0.2:
                failures.append(f"健康基线下车没动（位移 {moved:.3f} m）")
            if peak_out < 0.2:
                failures.append(f"门放行却把速度削掉了（输出峰值 {peak_out:.3f}）")
            print(
                "提示：本阶段只证明门不误拦。要证明它真能拦，还需用\n"
                "      gate_require_bridge:=true 重启后再跑一次。"
            )

        if failures:
            print("\nFAIL: safety gate 判据未通过：")
            for failure in failures:
                print(f"  - {failure}")
            return 1

        if bypassed:
            print("\nPASS: 旁通模式下速度无条件透传（对照成立）")
        elif injected:
            print(
                "\nPASS: 门的输入非零、输出归零、物理车静止 —— 车停住只能归因于门本身"
            )
        else:
            print("\nPASS: 健康基线下门放行、不削速、车真的动")
        return 0
    finally:
        verifier.spin_for(0.3, (0.0, 0.0))
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    sys.exit(main())
