#!/usr/bin/env python3
# pyright: reportMissingImports=false, reportAttributeAccessIssue=false, reportOptionalMemberAccess=false

"""长时程判据：连续导航若干分钟，断言定位误差不随时间单调累积。

## 补的是哪个洞

现有 8 条判据的单次运动时长都很短 —— `verify_motion_chain` / `verify_gimbal_decoupling`
/ `verify_safety_gate` 各 1.5 s，`verify_nav_loop` / `verify_obstacle_avoidance` 走 3–4 m
共几十秒。**没有任何一条做长时程连续导航。**

写它的直接动因：2026-08-08 用户手动连续发 goal 跑了一段时间后，`/odom` 发散到
`z = 721512 m`，而 Gazebo 真值显示车老老实实在地上。**前几个 goal 完全正常。**
当时 8 条判据全过 —— 因为没有一条跑得够久。

累积型故障的共同特征：**误差随时间单调增长，而不是某一刻突然出错。** 所以本判据
不看"某次导航准不准"，看的是"误差有没有趋势"。

## ⚠ 本判据尚未复现出它想抓的那个 bug

必须如实写在这里，否则后来人会误以为它已被证明有效：

把 `satu_acc` 退回 3.0（重现 2026-08-08 那个 bug）后跑 **16 圈 / 32 个航点 / 245 s**，
**判据 PASS，完全没有发散**：误差峰值 0.160 m、斜率 −0.0012 m/min、路程尺度 1.017。

同时确认失效机理**确实在生效** —— 探针实测 800 个 IMU 样本里，`satu_acc=3.0` 时
y/z 两轴 **800/800 次全部触发**饱和门（峰值 y=8.325、z=5.189 m/s²，门槛 2.97），
而 `satu_acc=30.0` 时 0/800。所以"观测被摘除"是真的，但**摘除本身不足以致发散**。

结论：~~`satu_acc` 错配是**必要条件而非充分条件**。~~ **2026-08-12 复核后撤回**：
`satu_acc` 连必要条件都不是。后来的四轮碰撞实验证明，发散的输入是
`VelocityControl`（运动学赋值速度）与接触约束冲突造出的**非物理伪加速度**
（顶墙时 `0.5 m/s ÷ 1 ms = 500 m/s²`，三分量预测与实测闭合到 1.1%），
与本判据这段"y/z 两轴 800/800 触发"是两回事 —— 那 800/800 是**静止重力分量**
就超过 2.97 门槛，属于配置错配，不是发散成因。
2026-08-14 的同输入 bag 回放已完成这一步最小隔离：固定 IMU+点云输入，仅切换
`mapping.satu_acc`，30.0 侧有 2943 个三轴同越阈样本、`|p|max=8008.606 m`；600.0
侧没有任何轴越 594，却在更早时刻发散至 `|p|max=654812.542 m`（约为前者 81.8 倍）。
所以逐轴接受/拒绝策略会因果影响轨迹；在这份污染输入上拒绝观测是相对缓解，却仍发散到
8 km。“三轴全拒导致发散”假设应退休，“调某个 `satu_acc` 就能修好仿真”也不成立。
两条轨迹在原始输入首次三轴同越 29.7 前已经分叉。

2026-08-15 又在当前 `1 us` 点云时间语义下重录同一碰撞指令并完成两套五组矩阵：
`velocity` 的标量 30、x/y/z 单轴 30、标量 600 最大 `|p|` 依次为
14756 / 650404 / 548728 / 357136 / 645999 m，全部失控；`force` 五组均保持在
2.424 至 2.427 m。最硬的排除结论是旧 `0.1 s` 点云时间不是必要条件；profile 介入则足以
支持 launch 默认改为 `force`，`velocity` 只保留为显式负例，但不等于 ESKF 内部单变量隔离。

仍未隔离的是 Point-LIO 内部残差、增益和状态交叉协方差怎样放大错误输入。两种执行器会
产生不同的真实轨迹与点云，不能把 profile A/B 写成“只替换 IMU 数值”的同输入实验；
也不能据此外推实车。除非后续在物理一致的 force 输入或实车 bag 上再次发散，不再为这个
仿真特有故障优先侵入式仪表化 ESKF。完整事实见 `docs/DECISIONS.md` 顶部的 2026-08-15 条目。

当前碰撞序列已复现与用户手动运行同类的公里级发散，但没有证明两次运行逐事件相同；
GUI、运行时长和具体 goal 序列仍不能从现有记录中完全还原。

因此本判据当前的定位是：**回归保护**（防止将来引入新的累积型漂移），而不是
"`satu_acc` 修复已被验证"的证据。

判据本身的有效性用**注入法**证明过：在误差上人为叠加 `0.02 m/s` 的线性漂移后，
判据 1/2/3 同时点亮（峰值 1.272 m、斜率 +1.19 m/min、两半段比值 2.91）。
所以它确实能抓累积型漂移，只是抓不到那次发散的真实成因。

## 判据（4 条 + 真值守卫）

1. **误差上限** —— 任意时刻误差不超过 `MAX_ERROR_M`。抓突发发散。
2. **无单调增长趋势** —— 把误差序列按时间做最小二乘线性拟合，斜率不超过
   `MAX_DRIFT_RATE_M_PER_MIN`。抓零偏、观测权重等缓慢累积型故障。
3. **后半段不显著劣于前半段** —— 后半段误差中位数 / 前半段 ≤ `MAX_HALF_RATIO`。
   与 2 互补：斜率对少数离群点敏感，中位数比值更稳。
4. **路程尺度** —— 全程 LIO 累计路程 / 真值累计路程落在 `[0.85, 1.15]`。
   抓"方向对但尺度错"（那正是 `acc_norm` 配错的形态）。
5. **真值必须全程新鲜** —— 由 `GroundTruthGuard` 保证。长时程运行**最容易**踩到
   ros_gz_bridge 中途断开，而陈旧缓存会让误差看起来冻结在一个小值上，反而"更好看"。

## 为什么用相对位姿误差而不是绝对差

`/odom` 与 Gazebo 真值的原点和朝向不一致（前者由 Point-LIO 在启动位姿处建立）。所以
先用第一帧的两套位姿解出一个固定的刚体变换，之后所有真值都换算到 odom 系再比。这个
变换只解一次、不随时间更新 —— 否则就把要测的漂移一起吸收掉了。

## 用法

    ros2 launch sentry_simulation simulation_bringup.launch.py drive_profile:=force headless:=true use_rviz:=false
    ros2 run sentry_simulation verify_long_run_drift --ros-args -p use_sim_time:=true

    # 缩短/延长（默认 4 圈；本机力控实测约 63 秒）
    ros2 run sentry_simulation verify_long_run_drift --ros-args -p use_sim_time:=true -p laps:=6
"""

import math
import sys
import time

import rclpy
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient
from rclpy.qos import qos_profile_sensor_data
from sentry_simulation.ground_truth_guard import GroundTruthGuard

# 航点：+x 直线往返，避开 obstacle_low(2.0,1.6) / obstacle_mid(0,2.0) / obstacle_tall(-2.5,0)。
# 刻意不绕障 —— 本判据测的是定位随时间的累积，不是路径规划。
WAYPOINTS = ((3.0, 0.0), (0.0, 0.0))
DEFAULT_LAPS = 4

SERVER_WAIT_S = 30.0
GOAL_TIMEOUT_S = 90.0
SAMPLE_PERIOD_S = 0.25

MAX_ERROR_M = 0.60
MAX_DRIFT_RATE_M_PER_MIN = 0.15
MAX_HALF_RATIO = 2.5
MIN_PATH_SCALE = 0.85
MAX_PATH_SCALE = 1.15
MIN_SAMPLES = 120


def _yaw(q) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def _linear_slope(times: list, values: list) -> float:
    """最小二乘斜率（单位/秒）。样本不足或时间无跨度时返回 0。"""
    n = len(times)
    if n < 2:
        return 0.0
    mean_t = sum(times) / n
    mean_v = sum(values) / n
    denom = sum((t - mean_t) ** 2 for t in times)
    if denom < 1e-12:
        return 0.0
    return sum((t - mean_t) * (v - mean_v) for t, v in zip(times, values)) / denom


def _median(values: list) -> float:
    if not values:
        return float("nan")
    ordered = sorted(values)
    mid = len(ordered) // 2
    if len(ordered) % 2:
        return ordered[mid]
    return 0.5 * (ordered[mid - 1] + ordered[mid])


def _path_length(poses: list) -> float:
    return sum(
        math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(poses, poses[1:])
    )


class DriftVerifier:
    def __init__(self, node) -> None:
        self.node = node
        self.gt = None
        self.odom = None
        self.gt_guard = GroundTruthGuard(node)

        self.samples: list[tuple[float, float]] = []   # (t_since_start, error_m)
        self.gt_track: list[tuple[float, float]] = []
        self.odom_track: list[tuple[float, float]] = []
        # T_odom_gt：只在第一帧解一次。若每次都重解，就把要测的漂移吸收掉了。
        self._align = None
        self._t0 = None

        node.create_subscription(
            Odometry, "/sim/odometry_gt", self._on_gt, qos_profile_sensor_data
        )
        node.create_subscription(Odometry, "/odom", self._on_odom, qos_profile_sensor_data)

    def _on_gt(self, msg: Odometry) -> None:
        self.gt_guard.observe(msg)
        self.gt = (msg.pose.pose.position.x, msg.pose.pose.position.y, _yaw(msg.pose.pose.orientation))

    def _on_odom(self, msg: Odometry) -> None:
        self.odom = (
            msg.pose.pose.position.x,
            msg.pose.pose.position.y,
            _yaw(msg.pose.pose.orientation),
        )

    def spin(self, duration_s: float) -> None:
        deadline = time.monotonic() + duration_s
        while time.monotonic() < deadline:
            rclpy.spin_once(self.node, timeout_sec=0.05)

    def wait_ready(self, timeout_s: float = 90.0) -> bool:
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            self.spin(0.2)
            if self.gt is not None and self.odom is not None:
                return True
        return False

    def _solve_alignment(self) -> None:
        """由同一时刻的两套位姿解 T_odom_gt = (yaw, tx, ty)。"""
        gx, gy, gyaw = self.gt
        ox, oy, oyaw = self.odom
        yaw = oyaw - gyaw
        cos_y, sin_y = math.cos(yaw), math.sin(yaw)
        self._align = (yaw, ox - (cos_y * gx - sin_y * gy), oy - (sin_y * gx + cos_y * gy))

    def sample(self) -> None:
        if self.gt is None or self.odom is None:
            return
        if self._align is None:
            self._solve_alignment()
            self._t0 = time.monotonic()
        yaw, tx, ty = self._align
        cos_y, sin_y = math.cos(yaw), math.sin(yaw)
        gx, gy, _ = self.gt
        # 真值换算到 odom 系后再与 LIO 比。
        gt_in_odom = (cos_y * gx - sin_y * gy + tx, sin_y * gx + cos_y * gy + ty)
        error = math.hypot(self.odom[0] - gt_in_odom[0], self.odom[1] - gt_in_odom[1])
        self.samples.append((time.monotonic() - self._t0, error))
        self.gt_track.append((gx, gy))
        self.odom_track.append((self.odom[0], self.odom[1]))


def main() -> int:
    rclpy.init()
    node = rclpy.create_node("verify_long_run_drift")
    laps = int(node.declare_parameter("laps", DEFAULT_LAPS).value)
    verifier = DriftVerifier(node)
    failures: list[str] = []

    try:
        if not verifier.wait_ready():
            print("FAIL: 收不到 /sim/odometry_gt 或 /odom；需先启动 simulation_bringup")
            return 2

        client = ActionClient(node, NavigateToPose, "navigate_to_pose")
        print(f"waiting for navigate_to_pose action server (max {SERVER_WAIT_S:.0f}s)...")
        if not client.wait_for_server(timeout_sec=SERVER_WAIT_S):
            print("FAIL: navigate_to_pose 不可用；Nav2 lifecycle 可能未 active")
            return 2

        total = laps * len(WAYPOINTS)
        print(f"计划 {laps} 圈 × {len(WAYPOINTS)} 航点 = {total} 个 goal\n")
        reached = 0

        for lap in range(laps):
            for index, (gx, gy) in enumerate(WAYPOINTS):
                goal = NavigateToPose.Goal()
                goal.pose = PoseStamped()
                goal.pose.header.frame_id = "map"
                goal.pose.header.stamp = node.get_clock().now().to_msg()
                goal.pose.pose.position.x = float(gx)
                goal.pose.pose.position.y = float(gy)
                goal.pose.pose.orientation.w = 1.0

                send_future = client.send_goal_async(goal)
                rclpy.spin_until_future_complete(node, send_future, timeout_sec=60.0)
                handle = send_future.result()
                if handle is None or not handle.accepted:
                    failures.append(f"第 {lap + 1} 圈航点 {index} 的 goal 未被接受")
                    break

                result_future = handle.get_result_async()
                deadline = time.time() + GOAL_TIMEOUT_S
                next_sample = time.monotonic()
                while not result_future.done() and time.time() < deadline:
                    rclpy.spin_once(node, timeout_sec=0.05)
                    if time.monotonic() >= next_sample:
                        verifier.sample()
                        next_sample += SAMPLE_PERIOD_S

                if not result_future.done():
                    handle.cancel_goal_async()
                    verifier.spin(1.0)
                    failures.append(f"第 {lap + 1} 圈航点 {index} 超时（{GOAL_TIMEOUT_S:.0f}s）")
                    break
                reached += 1

                # 停稳段也采样：静止时误差本该持平，若仍在涨就是纯零偏累积。
                for _ in range(8):
                    verifier.spin(SAMPLE_PERIOD_S)
                    verifier.sample()

            errors = [e for _, e in verifier.samples]
            if errors:
                print(
                    f"  第 {lap + 1}/{laps} 圈结束：样本 {len(errors)}，"
                    f"当前误差 {errors[-1]:.3f} m，本轮最大 {max(errors):.3f} m"
                )
            if failures:
                break

        # ------------------------------------------------------------- 汇总
        samples = verifier.samples
        errors = [e for _, e in samples]
        times = [t for t, _ in samples]
        duration = times[-1] if times else 0.0

        print(f"\n到达航点        = {reached}/{total}")
        print(f"采样            = {len(samples)} 条，跨时 {duration:.1f} s")
        print(f"真值状态        = {verifier.gt_guard.describe()}")

        if len(samples) < MIN_SAMPLES:
            failures.append(f"样本只有 {len(samples)} 条，不足 {MIN_SAMPLES}，趋势不可判")
            print("\nFAIL: 样本不足：")
            for item in failures:
                print(f"  - {item}")
            return 1

        max_error = max(errors)
        slope_per_min = _linear_slope(times, errors) * 60.0
        half = len(errors) // 2
        first_half, second_half = _median(errors[:half]), _median(errors[half:])
        ratio = second_half / first_half if first_half > 1e-6 else float("inf")
        gt_path, odom_path = _path_length(verifier.gt_track), _path_length(verifier.odom_track)
        scale = odom_path / gt_path if gt_path > 1e-6 else float("nan")

        print(f"误差最大值      = {max_error:.3f} m  (max {MAX_ERROR_M})")
        print(
            f"误差线性斜率    = {slope_per_min:+.4f} m/min  "
            f"(max {MAX_DRIFT_RATE_M_PER_MIN})"
        )
        print(
            f"前/后半段中位数 = {first_half:.3f} / {second_half:.3f} m  "
            f"比值 {ratio:.2f}  (max {MAX_HALF_RATIO})"
        )
        print(
            f"路程            = LIO {odom_path:.2f} m vs 真值 {gt_path:.2f} m  "
            f"尺度 {scale:.3f}  (allow [{MIN_PATH_SCALE}, {MAX_PATH_SCALE}])"
        )

        gt_ok, gt_why = verifier.gt_guard.check()
        if not gt_ok:
            failures.append(gt_why)
        if reached < total:
            failures.append(f"只到达 {reached}/{total} 个航点")
        if max_error > MAX_ERROR_M:
            failures.append(f"定位误差峰值 {max_error:.3f} m 超过 {MAX_ERROR_M}")
        if slope_per_min > MAX_DRIFT_RATE_M_PER_MIN:
            failures.append(
                f"误差随时间单调增长 {slope_per_min:+.4f} m/min，"
                f"超过 {MAX_DRIFT_RATE_M_PER_MIN} —— 零偏累积型漂移的特征。"
                "首查输入物理性、IMU 单位/时基及 Point-LIO 观测权重配置"
            )
        if math.isfinite(ratio) and ratio > MAX_HALF_RATIO:
            failures.append(
                f"后半段误差中位数是前半段的 {ratio:.2f} 倍，超过 {MAX_HALF_RATIO}"
            )
        elif not math.isfinite(ratio):
            failures.append("前半段误差中位数为零，无法比较两半段")
        if math.isfinite(scale) and not MIN_PATH_SCALE <= scale <= MAX_PATH_SCALE:
            failures.append(
                f"LIO 累计路程是真值的 {scale:.3f} 倍，超出 "
                f"[{MIN_PATH_SCALE}, {MAX_PATH_SCALE}]"
            )

        if failures:
            print("\nFAIL: 长时程漂移判据未通过：")
            for item in failures:
                print(f"  - {item}")
            return 1

        print(
            f"\nPASS: 连续导航 {duration:.0f} s / {reached} 个航点，"
            "定位误差无累积趋势、路程尺度正确"
        )
        return 0
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    sys.exit(main())
