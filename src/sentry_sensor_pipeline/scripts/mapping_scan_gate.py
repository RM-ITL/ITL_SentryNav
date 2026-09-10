#!/usr/bin/env python3
"""丢弃没有建图信息的扫描，避免空首帧锁住静止建图初始化。"""

import math

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan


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
        self.publisher = self.create_publisher(LaserScan, 'scan_out', qos_profile_sensor_data)
        self.subscription = self.create_subscription(
            LaserScan, 'scan_in', self.on_scan, qos_profile_sensor_data)
        self.started = False

    def on_scan(self, scan):
        if not has_mapping_returns(scan, self.minimum):
            return
        if not self.started:
            self.get_logger().info('已收到有效扫描，开始向建图节点转发；保留原时间戳与坐标系')
            self.started = True
        self.publisher.publish(scan)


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
