#!/usr/bin/env python3
"""socat 伪 pty 回环：真实串口路径的端到端判据。

链路：

    sentry_bridge ──/tmp/ptyA──[socat]──/tmp/ptyB──► fake_lower_computer.py
                  ◄──────────────────────────────────

这是本仓第一个**不需要实车、也不需要 Gazebo**就能验证真串口收发的判据。它覆盖单测覆盖不到的
三件事：真实 fd 上的粘包/断包、两侧超时行为的相互作用、以及协议两侧实现（C++ / Python）是否
真的对同一份字节布局达成一致——后者是"文档写对了但两边实现跑偏"这类问题的唯一防线。

判据（全部来自本包 PROTOCOL.md，wire v3）：
1. 下行到达：假下位机的 rx_count_a1/a2/a3 都在增长（§6.6）
2. 上行到达：bridge 发布 gimbal/state 与 chassis/state（§6.4 / §6.6.1）
3. **端到端速度闭环**：cmd_vel → 0xA1 字节 → 电控二级旋转 → 0xB4 → 反变换 ≈ 原指令（§6.6.1 ①）
4. 链路健康：bridge_status.degraded == False（决定 safety_gate 是否放行）
5. 解析器干净：parser_slides / crc_failures / length_mismatches 全为 0
6. **无条件发 0xA3**：即使没有决策节点也必须在发（§7.1.1，否则电控会 fail-closed 关云台）
"""

from __future__ import annotations

import os
import math
import re
import shutil
import signal
import subprocess
import sys
import tempfile
import time
import unittest


# ⚠ 必须在 import rclpy 之前隔离 DDS 域。
#
# 本判据要往裸话题 `cmd_vel` 上发速度（bridge 就订阅这个），而 `colcon test` 会并行跑多个包，
# sentry_frame_adapter 的节点级测试也在读 `cmd_vel`。不隔离的话本判据发的 0.8 m/s 会串到
# 那边去，把它的用例打红——这是实际踩到过的，现象是 last_output_.linear.x 恰好等于本文件的
# CMD_VX。ROS_LOCALHOST_ONLY 再挡一层，避免污染同网段其他机器。
os.environ["ROS_DOMAIN_ID"] = os.environ.get("SENTRY_BRIDGE_TEST_DOMAIN_ID", "77")
os.environ["ROS_LOCALHOST_ONLY"] = "1"

import rclpy  # noqa: E402
from geometry_msgs.msg import Twist  # noqa: E402
from rclpy.node import Node  # noqa: E402
from sentry_interfaces.msg import BridgeStatus  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
FAKE_LOWER = os.path.join(HERE, "fake_lower_computer.py")

# 判据阈值
SETTLE_S = 3.0          # 起链路 + 让各频率跑够样本
CMD_VX, CMD_VY, CMD_W = 0.8, -0.3, 2.0   # CMD_W 用 verify_spin_nav 的基线指令值
SPIN_GAIN = 0.977       # 假下位机模拟的稳态跌落，与 verify_spin_nav 实测 1.955/2.0 一致
VEL_TOL = 0.05          # 反变换闭环容差 m/s
W_TOL = 0.10            # 角速度容差 rad/s


def require(binary: str) -> str:
    path = shutil.which(binary)
    if path is None:
        raise unittest.SkipTest(f"{binary} 不可用，跳过回环判据")
    return path


class Harness:
    """起 socat + fake_lower_computer + sentry_bridge，退出时保证零残留。"""

    def __init__(self) -> None:
        self.tmpdir = tempfile.mkdtemp(prefix="sentry_bridge_loopback_")
        self.pty_up = os.path.join(self.tmpdir, "ptyA")    # bridge 侧
        self.pty_low = os.path.join(self.tmpdir, "ptyB")   # 假下位机侧
        self.procs: list[subprocess.Popen] = []

    def start(self) -> None:
        socat = require("socat")
        # start_new_session=True：每个子进程自成进程组，退出时整组一起收。
        # `ros2 run` 是个包装器，SIGINT 发给它**不一定**传到真正的节点进程——实测漏过一个
        # sentry_bridge_node 残留。本仓要求判据零残留（scripts/clean_sim_runtime.sh 的同款纪律）。
        self.procs.append(subprocess.Popen(
            [socat, "-d", "-d",
             f"pty,raw,echo=0,link={self.pty_up}",
             f"pty,raw,echo=0,link={self.pty_low}"],
            stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
            start_new_session=True))
        for _ in range(100):
            if os.path.exists(self.pty_up) and os.path.exists(self.pty_low):
                break
            time.sleep(0.05)
        else:
            raise RuntimeError("socat 未能创建 pty 对")

        self.procs.append(subprocess.Popen(
            [sys.executable, FAKE_LOWER, self.pty_low, "--duration", "60"],
            stdout=subprocess.PIPE, stderr=subprocess.PIPE,
            start_new_session=True))

        # 显式继承隔离后的域，别依赖 Popen 默认继承（将来有人加 env= 就会静默失去隔离）
        env = dict(os.environ)
        env["ROS_DOMAIN_ID"] = os.environ["ROS_DOMAIN_ID"]
        env["ROS_LOCALHOST_ONLY"] = "1"
        self.procs.append(subprocess.Popen(
            ["ros2", "run", "sentry_bridge", "sentry_bridge_node",
             "--ros-args",
             "-p", "use_serial:=true",
             "-p", "mock_serial:=false",
             "-p", f"device_name:={self.pty_up}",
             "-p", "decision_default_permit:=false"],
            env=env, stdout=subprocess.PIPE, stderr=subprocess.PIPE,
            start_new_session=True))

    def stop(self) -> None:
        """整进程组收尾，确保零残留。"""
        def signal_group(proc: subprocess.Popen, sig: int) -> None:
            if proc.poll() is not None:
                return
            try:
                os.killpg(os.getpgid(proc.pid), sig)
            except (ProcessLookupError, PermissionError):
                pass

        for proc in reversed(self.procs):
            signal_group(proc, signal.SIGINT)
        deadline = time.time() + 5.0
        for proc in reversed(self.procs):
            while proc.poll() is None and time.time() < deadline:
                time.sleep(0.05)
        # SIGINT 没收干净的一律 SIGKILL 整组
        for proc in reversed(self.procs):
            signal_group(proc, signal.SIGKILL)
            try:
                proc.wait(timeout=3)
            except subprocess.TimeoutExpired:
                pass
        shutil.rmtree(self.tmpdir, ignore_errors=True)

        survivors = [proc.pid for proc in self.procs if proc.poll() is None]
        if survivors:
            raise AssertionError(f"判据留下了残留进程: {survivors}")


class Observer(Node):
    def __init__(self) -> None:
        super().__init__("serial_loopback_observer")
        self.cmd_pub = self.create_publisher(Twist, "cmd_vel", 10)
        self.status: BridgeStatus | None = None
        self.chassis_gimbal_frame: list[Twist] = []
        self.chassis_raw: list[Twist] = []
        self.gimbal_state_count = 0
        self.create_subscription(
            BridgeStatus, "sentry_bridge/status", self._on_status, 10)
        self.create_subscription(
            Twist, "chassis/feedback_gimbal_frame", self.chassis_gimbal_frame.append, 10)
        self.create_subscription(Twist, "chassis/state", self.chassis_raw.append, 10)
        # 只数条数，内容由 codec 单测覆盖
        from autoaim_msgs.msg import GimbalState
        self.create_subscription(GimbalState, "gimbal/state", self._on_gimbal, 50)

    def _on_status(self, msg: BridgeStatus) -> None:
        self.status = msg

    def _on_gimbal(self, msg) -> None:
        del msg
        self.gimbal_state_count += 1

    def publish_cmd(self) -> None:
        twist = Twist()
        twist.linear.x = CMD_VX
        twist.linear.y = CMD_VY
        twist.angular.z = CMD_W
        self.cmd_pub.publish(twist)


def parse_counters(diagnostic: str) -> dict[str, int]:
    """从 BridgeStatus.diagnostic 里抽出 §9 计数器。"""
    out: dict[str, int] = {}
    for key in ("slides", "crc_fail", "len_mismatch", "unknown", "overflow", "tx_drop"):
        match = re.search(rf"{key}=(\d+)", diagnostic)
        if match:
            out[key] = int(match.group(1))
    match = re.search(r"rx b1=(\d+) b4=(\d+)", diagnostic)
    if match:
        out["rx_b1"] = int(match.group(1))
        out["rx_b4"] = int(match.group(2))
    return out


class SerialLoopbackTest(unittest.TestCase):
    harness: Harness
    observer: Observer

    @classmethod
    def setUpClass(cls) -> None:
        require("socat")
        cls.harness = Harness()
        cls.harness.start()
        rclpy.init()
        cls.observer = Observer()

        # 持续发 cmd_vel（0xA1 有 200 ms 超时，必须持续发才能测到非零闭环）
        end = time.time() + SETTLE_S
        while time.time() < end:
            cls.observer.publish_cmd()
            rclpy.spin_once(cls.observer, timeout_sec=0.02)

    @classmethod
    def tearDownClass(cls) -> None:
        cls.observer.destroy_node()
        rclpy.shutdown()
        cls.harness.stop()

    def _pump(self, seconds: float = 0.5) -> None:
        end = time.time() + seconds
        while time.time() < end:
            self.observer.publish_cmd()
            rclpy.spin_once(self.observer, timeout_sec=0.02)

    def test_01_上行帧到达上位机(self):
        """§6.4 / §6.6.1：真实 fd 上读到并解析出 0xB1 与 0xB4。"""
        self._pump()
        self.assertIsNotNone(self.observer.status, "没有收到 BridgeStatus")
        counters = parse_counters(self.observer.status.diagnostic)
        self.assertGreater(counters.get("rx_b1", 0), 0, "没有解析出任何 0xB1 GimbalState")
        self.assertGreater(counters.get("rx_b4", 0), 0, "没有解析出任何 0xB4 ChassisState")
        self.assertGreater(self.observer.gimbal_state_count, 0, "gimbal/state 没有发布")

    def test_02_解析器零重同步零校验失败(self):
        """§4.3 / §9：pty 上不该有任何粘包断包损伤，计数器必须全零。"""
        self._pump()
        counters = parse_counters(self.observer.status.diagnostic)
        self.assertEqual(counters.get("slides"), 0, "出现滑窗重同步，说明字节流被打乱")
        self.assertEqual(counters.get("crc_fail"), 0)
        self.assertEqual(counters.get("len_mismatch"), 0)
        self.assertEqual(counters.get("unknown"), 0)
        self.assertEqual(counters.get("overflow"), 0)
        self.assertEqual(counters.get("tx_drop"), 0)

    def test_03_链路健康且未降级(self):
        """决定 safety_gate 是否放行（gate_require_bridge 默认 true）。"""
        self._pump()
        status = self.observer.status
        self.assertEqual(status.mode, BridgeStatus.MODE_SERIAL)
        self.assertTrue(status.online, f"bridge 未 online: {status.diagnostic}")
        self.assertFalse(status.degraded, f"bridge degraded: {status.diagnostic}")

    def test_04_下行帧真的到了对端(self):
        """§6.6：对端 rx_count 增长即证明 0xA1/0xA2/0xA3 字节确实发出去了。

        peer_lost 由 bridge 按 LinkStatus 差分算出；三路都为 0 说明零丢帧。
        """
        self._pump()
        diagnostic = self.observer.status.diagnostic
        match = re.search(r"peer_lost=(\d+)/(\d+)/(\d+)", diagnostic)
        if match is None:
            self.fail(f"diagnostic 里没有 peer_lost: {diagnostic}")
        losses = [int(group) for group in match.groups()]
        self.assertEqual(losses, [0, 0, 0], f"对端丢帧: {diagnostic}")

    def test_05_端到端速度闭环且坐标符号一致(self):
        """★ 核心判据（§6.6.1 ①）。

        cmd_vel → 0xA1 字节 → 假下位机按 yaw_odom 做二级旋转 → 0xB4 底盘系 → bridge 反变换。
        闭合即证明：两侧对旋转方向的约定一致。符号错时偏差会是 2*yaw_odom，而底盘正在
        自旋（w=2.0），yaw_odom 一直在变，所以符号错**不可能**碰巧通过。
        """
        self.observer.chassis_gimbal_frame.clear()
        self._pump(1.5)
        samples = list(self.observer.chassis_gimbal_frame)
        self.assertGreater(len(samples), 10, "chassis/feedback_gimbal_frame 样本太少")

        # 取后半段，避开起链路阶段
        tail = samples[len(samples) // 2:]
        for sample in tail:
            self.assertAlmostEqual(
                sample.linear.x, CMD_VX, delta=VEL_TOL,
                msg="反变换后的 vx 与指令不符 —— 二级旋转符号约定不一致")
            self.assertAlmostEqual(
                sample.linear.y, CMD_VY, delta=VEL_TOL,
                msg="反变换后的 vy 与指令不符 —— 二级旋转符号约定不一致")

    def test_06_角速度在两个坐标系里同值(self):
        """§6.6.1 ②：w 不受坐标系影响，是唯一可与仿真基线直接对照的量。"""
        self._pump(0.8)
        raw = list(self.observer.chassis_raw)
        rotated = list(self.observer.chassis_gimbal_frame)
        self.assertGreater(len(raw), 5)
        self.assertGreater(len(rotated), 5)
        expected_w = CMD_W * SPIN_GAIN
        self.assertAlmostEqual(raw[-1].angular.z, expected_w, delta=W_TOL)
        self.assertAlmostEqual(rotated[-1].angular.z, expected_w, delta=W_TOL)
        self.assertAlmostEqual(raw[-1].angular.z, rotated[-1].angular.z, delta=1e-6,
                               msg="w 在两个坐标系里必须完全相同")

    def test_07_底盘系与云台系反馈确实不同(self):
        """反证：若二者恒等，说明反变换没生效或 yaw_odom 恒为 0，判据 05 就是假通过。"""
        self.observer.chassis_raw.clear()
        self._pump(0.8)
        raw = list(self.observer.chassis_raw)
        self.assertGreater(len(raw), 20)
        # 使用本次窗口内的二维变化；末尾 20 帧的 vx 可能恰好处于正弦峰值，
        # 即使旋转正常也会几乎不变。恒定 yaw 或直接回传指令仍会失败。
        first = raw[0].linear
        changes = [math.hypot(sample.linear.x - first.x, sample.linear.y - first.y)
                   for sample in raw]
        self.assertGreater(
            max(changes), 0.1,
            "底盘系速度没有随自旋变化 —— yaw_odom 可能恒为 0，判据 05 会假通过")

    def test_08_无决策节点也持续发送0xA3(self):
        """§7.1.1：帧必须一直发，值可以是 false。

        若因"没有决策发布者"而停发 0xA3，电控会在 500 ms 后 fail-closed 关掉云台，
        现场表现为"串口没通"。假下位机的 timeout_flags bit2 会记录这件事。
        """
        self._pump(1.0)
        diagnostic = self.observer.status.diagnostic
        lost = re.search(r"peer_lost=\d+/\d+/(\d+)", diagnostic)
        if lost is None:
            self.fail(f"diagnostic 里没有 peer_lost: {diagnostic}")
        # 本次测试全程没有任何决策发布者，但 0xA3 仍应零丢帧地到达对端
        self.assertEqual(int(lost.group(1)), 0, "0xA3 未持续发送（违反 §7.1.1）")

        flags = re.search(r"\bhistory_timeout_flags=0x([0-9A-Fa-f]{2})", diagnostic)
        if flags is None:
            self.fail(f"diagnostic 里没有 history_timeout_flags: {diagnostic}")
        self.assertEqual(
            int(flags.group(1), 16), 0,
            "上位机观测到过超时 —— 三条下行帧中有一条曾停发或迟到")


if __name__ == "__main__":
    unittest.main(verbosity=2)
