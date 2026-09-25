"""A 批 SLAM 适配器最终采纳检查的运行时验收（task-2026-09-14-near-cloud-software.md §3 A2/A3）。

场景：
- 正控：fresh 扫描（valid_until 远未到期）→ 采纳，/map 出现占用格。
- 入队前过期：valid_until 已过 → 入队前拒绝，无占用格，日志含入队拒绝。
- 采纳点过期（模拟内部队列驻留）：test_queue_delay_ms 注入 300 ms，valid_until =
  now+100 ms → 入队时有效、采纳时过期 → 拒绝，无占用格，日志含采纳点拒绝。
  对应计划 §3 A3.3 的“延迟注入 SLAM 同步队列”。
- 地面无效：ground_valid=false → 严格模式拒绝，无占用格。

每个场景独立进程（delay 参数不同），断言地图内容而非“是否收到地图”
（publishVisualizations 周期发布空图，即使无扫描采纳）。
"""

import math
import os
import signal
import subprocess
import sys
import time
from pathlib import Path

import pytest

# 注意：不设 ROS_LOCALHOST_ONLY——本机 FastDDS 下 localhost-only 会隔断 python
# 测试与 C++ 节点的发现（纯 python 链不受影响）；与 mapping_pipeline_runtime_test
# 一致，只用独立 DOMAIN_ID 隔离。
os.environ['ROS_DOMAIN_ID'] = os.environ.get('SENTRY_SLAM_ADMISSION_TEST_DOMAIN_ID', '206')

import rclpy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import OccupancyGrid
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from std_msgs.msg import Header
from sensor_msgs.msg import LaserScan
from sentry_interfaces.msg import ExpiringLaserScan, TerrainConsumerStatus
from tf2_ros import StaticTransformBroadcaster

REPO = Path(__file__).resolve().parents[2]
BINARY = Path(os.environ.get('SENTRY_LOCALIZATION_PREFIX',
                             str(REPO.parent / 'install/sentry_localization')))
ADAPTER = BINARY / 'lib/sentry_localization/expiring_slam_toolbox'
SLAM_PARAMS = REPO / 'sentry_localization/config/slam_toolbox_lio_mapping.yaml'


def stamp_ns(stamp):
    return int(stamp.sec) * 1000000000 + int(stamp.nanosec)


def make_message(stamp, valid_until_ns, ground_valid=True):
    """2 m 处三方向返回的扫描（40/0/-40 度），fake_yaw_base 系。"""
    header = Header(stamp=stamp, frame_id='fake_yaw_base')
    message = ExpiringLaserScan()
    message.header = header
    message.source = 'mapping_projection'
    message.ground_valid = ground_valid
    message.valid_until.sec = int(valid_until_ns // 1000000000)
    message.valid_until.nanosec = int(valid_until_ns % 1000000000)
    message.diagnostic = 'ok'
    scan = LaserScan()
    scan.header = header
    scan.angle_min = -math.pi
    scan.angle_max = math.pi
    scan.angle_increment = math.radians(1.0)
    scan.time_increment = 0.0
    scan.scan_time = 0.1
    scan.range_min = 0.3
    scan.range_max = 10.0
    scan.ranges = [float('inf')] * 360
    for degrees in (40, 0, -40):
        index = int((math.radians(degrees) + math.pi) / scan.angle_increment)
        scan.ranges[index] = 2.0
    message.scan = scan
    return message


class AdmissionHarness:
    def __init__(self, tmp_path, delay_ms=0):
        self.log = open(tmp_path / 'adapter.log', 'w')
        # 参数文件键 slam_toolbox: 不匹配带 ns 的节点 FQN（/admission_test/slam_toolbox），
        # 生成 /**: 通配键副本，避免静默回落默认值（base_footprint 之类）。
        params = SLAM_PARAMS.read_text()
        assert params.startswith('slam_toolbox:\n')
        config = tmp_path / 'params.yaml'
        config.write_text(params.replace('slam_toolbox:\n', '/**:\n', 1))
        args = [
            str(ADAPTER), '--ros-args',
            '-r', '__ns:=/admission_test',
            '-r', 'expiring_scan:=/admission_test/expiring_scan',
            '--params-file', str(config),
            '-p', 'minimum_time_interval:=0.0',
            '-p', 'map_update_interval:=0.3',
            '-p', 'strict_validity:=true',
            '-p', 'test_queue_delay_ms:=%d' % delay_ms,
        ]
        self.process = subprocess.Popen(args, stdout=self.log, stderr=self.log,
                                        start_new_session=True)
        rclpy.init()
        self.node = rclpy.create_node('admission_test_harness')
        self.maps = []
        self.consumers = []
        self.node.create_subscription(
            TerrainConsumerStatus, '/admission_test/consumer_status', self.consumers.append, 10)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        # map_name_ 默认绝对名 /map（ns remap 不影响）；domain 隔离保证不串。
        self.node.create_subscription(OccupancyGrid, '/map', self.maps.append, latched)
        self.publisher = self.node.create_publisher(
            ExpiringLaserScan, '/admission_test/expiring_scan', qos_profile_sensor_data)
        broadcaster = StaticTransformBroadcaster(self.node)
        transform = TransformStamped()
        transform.header.stamp = self.node.get_clock().now().to_msg()
        transform.header.frame_id = 'odom'
        transform.child_frame_id = 'fake_yaw_base'
        transform.transform.rotation.w = 1.0
        broadcaster.sendTransform(transform)
        self.spin(0.8)

    def spin(self, seconds):
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            rclpy.spin_once(self.node, timeout_sec=0.02)

    def publish_burst(self, count, valid_until_offset_ns):
        """发布 count 条扫描，间隔 0.21 s（> minimum_time_interval=0）。"""
        for _ in range(count):
            stamp = self.node.get_clock().now().to_msg()
            valid_until = stamp_ns(stamp) + valid_until_offset_ns
            self.publisher.publish(make_message(stamp, valid_until))
            self.spin(0.21)

    def occupied_cells(self):
        if not self.maps:
            return 0
        return sum(1 for value in self.maps[-1].data if value >= 90)

    def read_log(self):
        self.log.flush()
        with open(self.log.name) as handle:
            return handle.read()

    def close(self):
        if self.process.poll() is None:
            os.killpg(self.process.pid, signal.SIGINT)
            try:
                self.process.wait(timeout=8)
            except subprocess.TimeoutExpired:
                os.killpg(self.process.pid, signal.SIGKILL)
                self.process.wait(timeout=8)
        self.node.destroy_node()
        rclpy.shutdown()
        self.log.close()


def test_fresh_scan_is_adopted_into_map(tmp_path):
    harness = AdmissionHarness(tmp_path, delay_ms=0)
    try:
        harness.publish_burst(count=6, valid_until_offset_ns=int(5.0e9))
        harness.spin(1.2)  # 等 map_update_interval 发布
        assert harness.maps, '应收到地图（publishVisualizations 周期发布）'
        assert harness.occupied_cells() > 0, 'fresh 扫描应被采纳并产生占用格'
    finally:
        harness.close()


def test_entry_expired_scan_is_rejected(tmp_path):
    harness = AdmissionHarness(tmp_path, delay_ms=0)
    try:
        # valid_until = now - 1 s：到达时已过期 → 入队前拒绝。
        harness.publish_burst(count=6, valid_until_offset_ns=-int(1.0e9))
        harness.spin(1.2)
        assert harness.occupied_cells() == 0, '过期扫描不得产生占用格'
        assert any(s.diagnostic == 'expired_at_entry' for s in harness.consumers)
    finally:
        harness.close()


def test_adoption_expiry_with_injected_queue_delay(tmp_path):
    # A3.3 的 SLAM 同步队列延迟注入：入队时有效（now+100ms），
    # 注入 300ms 驻留后采纳时已过期 → 采纳点拒绝。
    harness = AdmissionHarness(tmp_path, delay_ms=300)
    try:
        harness.publish_burst(count=6, valid_until_offset_ns=int(0.1e9))
        harness.spin(1.2)
        assert harness.occupied_cells() == 0, '队列驻留期间到期的扫描不得新增地图证据'
        log = harness.read_log()
        assert '采纳点拒绝' in log and 'expired_at_adoption' in log, (
            '应记录采纳点过期拒绝（区别于入队前拒绝）')
        assert '入队前拒绝' not in log, '入队时扫描仍有效，不应触发入队前拒绝'
    finally:
        harness.close()


def test_ground_invalid_scan_is_rejected(tmp_path):
    harness = AdmissionHarness(tmp_path, delay_ms=0)
    try:
        for _ in range(6):
            stamp = harness.node.get_clock().now().to_msg()
            message = make_message(stamp, stamp_ns(stamp) + int(5.0e9), ground_valid=False)
            harness.publisher.publish(message)
            harness.spin(0.21)
        harness.spin(1.2)
        assert harness.occupied_cells() == 0, '地面无效的扫描不得产生占用格'
        assert any(s.diagnostic == 'ground_invalid' for s in harness.consumers)
    finally:
        harness.close()


def test_same_stamp_cannot_extend_a_queued_scans_deadline(tmp_path):
    harness = AdmissionHarness(tmp_path, delay_ms=300)
    try:
        stamp = harness.node.get_clock().now().to_msg()
        harness.publisher.publish(make_message(stamp, stamp_ns(stamp) + 100000000))
        harness.spin(0.05)
        harness.publisher.publish(make_message(stamp, stamp_ns(stamp) + 5000000000))
        harness.spin(0.8)
        assert harness.occupied_cells() == 0
        reasons = {s.diagnostic for s in harness.consumers}
        assert 'repeated_or_old_stamp' in reasons
        assert 'expired_at_adoption' in reasons
        # Upstream shouldProcessScan skips scan counters 2..4 during bootstrap.
        harness.publish_burst(6, 5000000000)
        harness.spin(1.0)
        assert harness.occupied_cells() > 0
    finally:
        harness.close()
