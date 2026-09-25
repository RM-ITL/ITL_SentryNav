#!/usr/bin/env python3
"""丢弃没有建图信息的扫描，避免空首帧锁住静止建图初始化。

A 批（task-2026-09-14-near-cloud-software.md §3 A2）增加 ExpiringLaserScan 封装路径：
按整条封装消息排队，出队/转发时另取当前时钟重查截止时间与同源可用性；
过期或地面不可用的扫描不转发，不能把被丢弃的返回当空闲证据。
既有 LaserScan 直通路径保持不变（legacy 链与既有测试依赖）。
"""

import math
import time
from collections import deque

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from sentry_interfaces.msg import ExpiringLaserScan, TerrainConsumerStatus


def has_mapping_returns(scan: LaserScan, minimum: int) -> bool:
    bounds = (scan.angle_min, scan.angle_max, scan.angle_increment,
              scan.range_min, scan.range_max)
    if not all(math.isfinite(value) for value in bounds):
        return False
    if scan.angle_increment <= 0 or scan.angle_max <= scan.angle_min:
        return False
    if scan.range_min < 0 or scan.range_max <= scan.range_min:
        return False
    # Karto 不使用 <=range_min 或 >=range_max 的读数更新地图。
    return sum(math.isfinite(value) and scan.range_min < value < scan.range_max
               for value in scan.ranges) >= minimum


class MappingScanGate(Node):
    def __init__(self):
        super().__init__('mapping_scan_gate')
        self.minimum = self.declare_parameter('min_valid_ranges', 3).value
        if not isinstance(self.minimum, int) or self.minimum < 1:
            raise ValueError('min_valid_ranges 必须是正整数')
        # A2：封装路径接受的投影来源；错误接线的来源明确拒绝。
        self.accepted_source = self.declare_parameter('accepted_source', 'mapping_projection').value
        # A3 延迟注入：出队后、转发前等待，模拟扫描门内部队列驻留。
        # 仅测试用（默认 0，生产无延迟）；转发前的重查覆盖这段驻留时间。
        self.forward_delay_ms = self.declare_parameter('test_forward_delay_ms', 0).value
        if not isinstance(self.forward_delay_ms, int) or self.forward_delay_ms < 0:
            raise ValueError('test_forward_delay_ms 必须是 >= 0 的整数')
        self.publisher = self.create_publisher(LaserScan, 'scan_out', qos_profile_sensor_data)
        self.expiring_publisher = self.create_publisher(
            ExpiringLaserScan, 'expiring_out', qos_profile_sensor_data)
        self.subscription = self.create_subscription(
            LaserScan, 'scan_in', self.on_scan, qos_profile_sensor_data)
        self.expiring_subscription = self.create_subscription(
            ExpiringLaserScan, 'expiring_in', self.on_expiring, qos_profile_sensor_data)
        self.started = False
        self.expiring_started = False
        self.pending = deque()
        self.generation = None
        self.last_stamp = 0
        self.last_now = 0
        self.consumer_pub = self.create_publisher(TerrainConsumerStatus, 'consumer_status', 10)
        self.timer = self.create_timer(0.01, self._drain)

    def on_scan(self, scan):
        if not has_mapping_returns(scan, self.minimum):
            return
        if not self.started:
            self.get_logger().info('已收到有效扫描，开始向建图节点转发；保留原时间戳与坐标系')
            self.started = True
        self.publisher.publish(scan)

    def on_expiring(self, message):
        if self.generation is not None and message.reset_generation < self.generation:
            return
        if self.generation is not None and message.reset_generation > self.generation:
            self.pending.clear()
            self.last_stamp = 0
        self.generation = message.reset_generation
        if len(self.pending) >= 32:
            self._report(message, False, 'pending_overflow')
            return
        self.pending.append((time.monotonic() + self.forward_delay_ms / 1000.0, message))

    def _drain(self):
        now_ns = self.get_clock().now().nanoseconds
        if now_ns < self.last_now:
            self.pending.clear()
            self.last_stamp = 0
        self.last_now = now_ns
        while self.pending and self.pending[0][0] <= time.monotonic():
            _, message = self.pending.popleft()
            self._forward_expiring(message)

    def _forward_expiring(self, message):
        # 出队（回调）即消费：另取当前时钟重查，不用消息水位代替。
        now_ns = self.get_clock().now().nanoseconds
        valid_until_ns = message.valid_until.sec * 1000000000 + message.valid_until.nanosec
        scan = message.scan
        stamp_ns = message.header.stamp.sec * 1000000000 + message.header.stamp.nanosec
        if (message.header != scan.header or stamp_ns <= self.last_stamp or stamp_ns > now_ns or
                message.header.stamp.sec < 0 or message.header.stamp.nanosec >= 1000000000 or
                message.valid_until.sec < 0 or message.valid_until.nanosec >= 1000000000):
            self._report(message, False, 'invalid_or_repeated_identity')
            return
        if message.source != self.accepted_source:
            self._report(message, False, 'source_mismatch')
            self.get_logger().warning(
                '拒绝来源为 %s 的封装扫描（期望 %s）' % (message.source, self.accepted_source),
                throttle_duration_sec=1.0)
            return
        if now_ns >= valid_until_ns:
            self._report(message, False, 'expired_at_forward')
            self.get_logger().warning(
                '封装扫描在转发时已到期（now=%.3f valid_until=%.3f）；不转发'
                % (now_ns * 1e-9, valid_until_ns * 1e-9), throttle_duration_sec=1.0)
            return
        if not message.ground_valid:
            self._report(message, False, 'ground_invalid')
            self.get_logger().warning(
                '封装扫描地面状态不可用（%s）；不转发' % message.diagnostic,
                throttle_duration_sec=1.0)
            return
        if not has_mapping_returns(scan, self.minimum):
            return
        if not self.expiring_started:
            self.get_logger().info('已收到有效封装扫描，开始转发；保留原时间戳与坐标系')
            self.expiring_started = True
        self.publisher.publish(scan)
        self.expiring_publisher.publish(message)
        self.last_stamp = stamp_ns
        self._report(message, True, 'ok')

    def _report(self, message, usable, diagnostic):
        result = TerrainConsumerStatus()
        result.header = message.header
        result.consumer = 'mapping_scan_gate'
        result.reset_generation = message.reset_generation
        result.consumed_at = self.get_clock().now().to_msg()
        result.valid_until = message.valid_until
        result.usable = usable
        result.accepted_points = len(message.scan.ranges) if usable else 0
        result.rejected_points = 0 if usable else len(message.scan.ranges)
        result.diagnostic = diagnostic
        self.consumer_pub.publish(result)


def main():
    rclpy.init()
    node = MappingScanGate()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
