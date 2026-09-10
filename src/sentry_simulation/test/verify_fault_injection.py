#!/usr/bin/env python3
"""确定性注入输入超时与 /clock 回拨，验证健康状态、零速和恢复语义。"""

import math
import statistics
import struct
import sys
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import Imu, JointState, PointCloud2, PointField
from sentry_interfaces.msg import SensorHealth, TfContractStatus


STEP_S = 0.01
GIMBAL_YAW = math.radians(30.0)
CMD = (0.4, 0.0)


def _near_zero(msg: Twist, tolerance: float = 1e-6) -> bool:
    return math.hypot(msg.linear.x, msg.linear.y) <= tolerance and abs(msg.angular.z) <= tolerance


def _median_xy(samples: list[Twist]) -> tuple[float, float]:
    return (
        statistics.median(msg.linear.x for msg in samples),
        statistics.median(msg.linear.y for msg in samples),
    )


class FaultHarness:
    def __init__(self, node) -> None:
        self.node = node
        self.clock_s = 10.0
        self.tick_index = 0
        self.sensor_health = None
        self.localization_health = None
        self.frame_status = None
        self.adapter_samples: list[Twist] = []
        self.executor_samples: list[Twist] = []

        clock_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
        )
        self.clock_pub = node.create_publisher(Clock, "/clock", clock_qos)
        self.cloud_pub = node.create_publisher(PointCloud2, "/fault/raw_cloud", 10)
        self.imu_pub = node.create_publisher(Imu, "/fault/raw_imu", 10)
        self.odom_pub = node.create_publisher(Odometry, "/fault/lio_odom", 10)
        self.joint_pub = node.create_publisher(JointState, "/fault/joint_states", 10)
        self.cmd_pub = node.create_publisher(Twist, "/fault/cmd_vel_nav2_result", 10)

        node.create_subscription(
            SensorHealth,
            "/fault/sensor_health",
            lambda msg: setattr(self, "sensor_health", msg),
            10,
        )
        node.create_subscription(
            SensorHealth,
            "/fault/localization_status",
            lambda msg: setattr(self, "localization_health", msg),
            10,
        )
        node.create_subscription(
            TfContractStatus,
            "/fault/frame_status",
            lambda msg: setattr(self, "frame_status", msg),
            10,
        )
        node.create_subscription(Twist, "/fault/cmd_vel_sim", self.adapter_samples.append, 10)
        node.create_subscription(
            Twist, "/fault/cmd_vel_chassis", self.executor_samples.append, 10
        )

    def _stamp(self):
        nanoseconds = int(round(self.clock_s * 1e9))
        stamp = Clock().clock
        stamp.sec = nanoseconds // 1_000_000_000
        stamp.nanosec = nanoseconds % 1_000_000_000
        return stamp

    def _publish_clock(self) -> None:
        msg = Clock()
        msg.clock = self._stamp()
        self.clock_pub.publish(msg)

    def _publish_inputs(self, yaw: float, publish_cmd: bool) -> None:
        stamp = self._stamp()
        if self.tick_index % 10 == 0:
            cloud = PointCloud2()
            cloud.header.stamp = stamp
            cloud.header.frame_id = "fault_lio_body"
            cloud.height, cloud.width = 1, 1
            cloud.point_step = cloud.row_step = 12
            cloud.fields = [PointField(name=name, offset=index*4,
                                      datatype=PointField.FLOAT32, count=1)
                            for index, name in enumerate(('x', 'y', 'z'))]
            cloud.data = struct.pack('<fff', 1.0, 0.0, 0.0)
            self.cloud_pub.publish(cloud)

        imu = Imu()
        imu.header.stamp = stamp
        imu.header.frame_id = "fault_lio_body"
        self.imu_pub.publish(imu)

        odom = Odometry()
        odom.header.stamp = stamp
        odom.header.frame_id = "camera_init"
        odom.child_frame_id = "body"
        odom.pose.pose.orientation.z = math.sin(yaw / 2.0)
        odom.pose.pose.orientation.w = math.cos(yaw / 2.0)
        self.odom_pub.publish(odom)

        joint = JointState()
        joint.header.stamp = stamp
        joint.name = ["chassis_to_big_yaw"]
        joint.position = [yaw]
        self.joint_pub.publish(joint)

        if publish_cmd:
            cmd = Twist()
            cmd.linear.x, cmd.linear.y = CMD
            self.cmd_pub.publish(cmd)

    def run(self, duration_s: float, publish_inputs: bool, yaw: float, publish_cmd: bool) -> None:
        deadline = time.monotonic() + duration_s
        next_tick = time.monotonic()
        while time.monotonic() < deadline:
            now = time.monotonic()
            if now < next_tick:
                rclpy.spin_once(self.node, timeout_sec=min(next_tick - now, STEP_S))
                continue
            self.clock_s += STEP_S
            self.tick_index += 1
            self._publish_clock()
            if publish_inputs:
                self._publish_inputs(yaw, publish_cmd)
            rclpy.spin_once(self.node, timeout_sec=0.0)
            next_tick += STEP_S

    def clear_outputs(self) -> None:
        self.adapter_samples.clear()
        self.executor_samples.clear()


def _check_healthy(harness: FaultHarness, failures: list[str], phase: str) -> None:
    if harness.sensor_health is None or not harness.sensor_health.healthy:
        diagnostic = getattr(harness.sensor_health, "diagnostic", "无消息")
        failures.append(f"{phase}: sensor health 未恢复健康（{diagnostic}）")
    if harness.localization_health is None or not harness.localization_health.healthy:
        diagnostic = getattr(harness.localization_health, "diagnostic", "无消息")
        failures.append(f"{phase}: localization health 未恢复健康（{diagnostic}）")
    if harness.frame_status is None or not harness.frame_status.healthy:
        diagnostic = getattr(harness.frame_status, "diagnostic", "无消息")
        failures.append(f"{phase}: frame adapter 未恢复健康（{diagnostic}）")


def main() -> int:
    rclpy.init()
    node = rclpy.create_node("verify_fault_injection")
    harness = FaultHarness(node)
    failures: list[str] = []

    try:
        # 先在 yaw=0 锁定 pose_adapter 的 fake yaw，再转到非零云台角。
        harness.run(1.0, publish_inputs=True, yaw=0.0, publish_cmd=False)
        harness.clear_outputs()
        harness.run(1.5, publish_inputs=True, yaw=GIMBAL_YAW, publish_cmd=True)
        _check_healthy(harness, failures, "非零云台基线")

        if not harness.adapter_samples or not harness.executor_samples:
            failures.append("非零云台基线: 速度链没有完整输出")
        else:
            adapter_xy = _median_xy(harness.adapter_samples[-40:])
            executor_xy = _median_xy(harness.executor_samples[-40:])
            expected_adapter = (CMD[0] * math.cos(GIMBAL_YAW), -CMD[0] * math.sin(GIMBAL_YAW))
            print(
                "非零云台基线: "
                f"adapter=({adapter_xy[0]:+.3f},{adapter_xy[1]:+.3f}) "
                f"executor=({executor_xy[0]:+.3f},{executor_xy[1]:+.3f})"
            )
            if math.dist(adapter_xy, expected_adapter) > 0.03:
                failures.append("非零云台基线: cmd_vel_adapter 的 R(yaw)^T 旋转不符")
            if math.dist(executor_xy, CMD) > 0.03:
                failures.append("非零云台基线: 两级旋转没有抵消")

        # 保持传感器、LIO、TF 和关节输入，只停止速度命令。
        harness.clear_outputs()
        harness.run(0.8, publish_inputs=True, yaw=GIMBAL_YAW, publish_cmd=False)
        adapter_zero = bool(harness.adapter_samples) and all(
            _near_zero(msg) for msg in harness.adapter_samples[-10:]
        )
        executor_zero = bool(harness.executor_samples) and all(
            _near_zero(msg) for msg in harness.executor_samples[-10:]
        )
        diagnostic = getattr(harness.frame_status, "diagnostic", "无消息")
        print(
            f"命令超时: adapter_zero={adapter_zero}, executor_zero={executor_zero}, "
            f"status={diagnostic}"
        )
        if not adapter_zero or not executor_zero:
            failures.append("命令超时: 下游没有稳定归零")
        if harness.frame_status is None or harness.frame_status.healthy or diagnostic != "cmd_vel_stale":
            failures.append(f"命令超时: frame adapter 状态错误（{diagnostic}）")

        # 先恢复，再把 /clock 从当前约 13 s 回拨到 1 s，并停止所有输入。
        harness.run(0.8, publish_inputs=True, yaw=GIMBAL_YAW, publish_cmd=True)
        harness.clock_s = 1.0
        harness._publish_clock()
        harness.clear_outputs()
        harness.run(0.8, publish_inputs=False, yaw=GIMBAL_YAW, publish_cmd=False)
        sensor_diag = getattr(harness.sensor_health, "diagnostic", "无消息")
        loc_diag = getattr(harness.localization_health, "diagnostic", "无消息")
        frame_diag = getattr(harness.frame_status, "diagnostic", "无消息")
        adapter_zero = bool(harness.adapter_samples) and all(
            _near_zero(msg) for msg in harness.adapter_samples[-10:]
        )
        executor_zero = bool(harness.executor_samples) and all(
            _near_zero(msg) for msg in harness.executor_samples[-10:]
        )
        print(
            "时钟回拨: "
            f"sensor={sensor_diag}, localization={loc_diag}, frame={frame_diag}, "
            f"adapter_zero={adapter_zero}, executor_zero={executor_zero}"
        )
        if harness.sensor_health is None or harness.sensor_health.healthy:
            failures.append("时钟回拨: sensor health 没有降级")
        if harness.localization_health is None or harness.localization_health.healthy:
            failures.append("时钟回拨: localization health 没有降级")
        if harness.frame_status is None or harness.frame_status.healthy:
            failures.append("时钟回拨: frame adapter 没有降级")
        if not adapter_zero or not executor_zero:
            failures.append("时钟回拨: 旧速度缓存没有立即且持续归零")

        # reset 后的第一帧定义新的 yaw_init；真实 Gazebo reset 会先把关节回到零位，
        # 因此先在零位重锁，再转到 30° 验证完整恢复。
        harness.run(0.6, publish_inputs=True, yaw=0.0, publish_cmd=False)
        harness.clear_outputs()
        harness.run(1.5, publish_inputs=True, yaw=GIMBAL_YAW, publish_cmd=True)
        _check_healthy(harness, failures, "回拨后恢复")
        if not harness.executor_samples or math.dist(_median_xy(harness.executor_samples[-40:]), CMD) > 0.03:
            failures.append("回拨后恢复: 速度链没有重新接通")

        if failures:
            print("FAIL: 故障注入判据未通过：")
            for failure in failures:
                print(f"  - {failure}")
            return 1

        print("PASS: 非零云台、命令超时、时钟回拨的降级/归零/恢复语义全部成立")
        return 0
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    sys.exit(main())
