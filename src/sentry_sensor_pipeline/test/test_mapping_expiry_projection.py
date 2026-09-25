"""A 批过期投影与扫描门的运行时验收（task-2026-09-14-near-cloud-software.md §3 A2）。

覆盖：
- 投影几何与 pointcloud_to_laserscan 对齐：地面点（intensity=0）→ 空 bin，
  真实障碍（离地 0.3 m）→ 2 m 返回。
- 有效期传播：valid_until = 参与返回与地面证据截止的最小值。
- strict_validity=true：到期成员整帧拒绝（不发布，不转成清空射线）；
  状态未配对拒绝。
- 扫描门：封装扫描出队时重查，过期/地面不可用不转发；新鲜转发 LaserScan。
"""

import math
import os
import signal
import subprocess
import sys
import time
from pathlib import Path

import pytest

os.environ['ROS_DOMAIN_ID'] = os.environ.get('SENTRY_MAPPING_EXPIRY_TEST_DOMAIN_ID', '203')
os.environ['ROS_LOCALHOST_ONLY'] = '1'

import numpy as np
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan, PointCloud2, PointField
from sentry_interfaces.msg import ExpiringLaserScan, TerrainCloudStatus
from tf2_ros import StaticTransformBroadcaster
from geometry_msgs.msg import TransformStamped

REPO = Path(__file__).resolve().parents[2]
PROJECTION = REPO / 'sentry_sensor_pipeline/scripts/mapping_projection.py'
GATE = REPO / 'sentry_sensor_pipeline/scripts/mapping_scan_gate.py'

FIELDS = [PointField(name=name, offset=offset, datatype=datatype, count=1)
          for name, offset, datatype in (
              ('x', 0, PointField.FLOAT32), ('y', 4, PointField.FLOAT32),
              ('z', 8, PointField.FLOAT32), ('intensity', 12, PointField.FLOAT32),
              ('t_sec', 16, PointField.INT32), ('t_nsec', 20, PointField.UINT32))]


def make_cloud(stamp, points):
    """points: (x, y, z, intensity, expiry_ns) 元组列表。"""
    cloud = PointCloud2()
    cloud.header.stamp = stamp
    cloud.header.frame_id = 'odom'
    cloud.height = 1
    cloud.width = len(points)
    cloud.is_dense = True
    cloud.is_bigendian = False
    cloud.point_step = 24
    cloud.row_step = 24 * len(points)
    records = np.zeros((len(points), 24), dtype=np.uint8)
    for index, (x, y, z, intensity, expiry_ns) in enumerate(points):
        records[index, 0:16] = np.array([x, y, z, intensity], dtype=np.float32).view(np.uint8)
        records[index, 16:20] = np.array([expiry_ns // 1000000000], dtype=np.int32).view(np.uint8)
        records[index, 20:24] = np.array(
            [expiry_ns % 1000000000], dtype=np.uint32).view(np.uint8)
    cloud.data = records.tobytes()
    cloud.fields = FIELDS
    return cloud


def make_status(stamp, valid_until_ns, ground_valid=True):
    status = TerrainCloudStatus()
    status.header.stamp = stamp
    status.header.frame_id = 'odom'
    status.watermark = stamp
    status.source = 'terrain_analysis_ext'
    status.ground_valid = ground_valid
    status.output_valid = ground_valid
    status.valid_until.sec = int(valid_until_ns // 1000000000)
    status.valid_until.nanosec = int(valid_until_ns % 1000000000)
    status.diagnostic = 'ok'
    return status


def spin(node, seconds):
    deadline = time.monotonic() + seconds
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.02)


class Chain:
    def __init__(self, tmp_path, strict):
        self.strict = strict
        self.log = open(tmp_path / 'projection.log', 'w')
        self.gate_log = open(tmp_path / 'gate.log', 'w')
        args = ['--ros-args', '-r', '__ns:=/expiry_test',
                '-p', 'strict_validity:=%s' % ('true' if strict else 'false'),
                '-r', 'cloud_in:=/expiry_test/terrain_map_ext',
                '-r', 'cloud_status_in:=/expiry_test/terrain_map_ext_status',
                '-r', 'scan_expiring_out:=/expiry_test/scan_expiring_raw']
        self.process = subprocess.Popen(
            [sys.executable, str(PROJECTION)] + args,
            stdout=self.log, stderr=self.log, start_new_session=True)
        rclpy.init()
        self.node = rclpy.create_node('expiry_projection_test')
        self.scans = []
        self.node.create_subscription(
            ExpiringLaserScan, '/expiry_test/scan_expiring_raw', self.scans.append,
            qos_profile_sensor_data)
        self.cloud_pub = self.node.create_publisher(
            PointCloud2, '/expiry_test/terrain_map_ext', qos_profile_sensor_data)
        self.status_pub = self.node.create_publisher(
            TerrainCloudStatus, '/expiry_test/terrain_map_ext_status', 10)
        broadcaster = StaticTransformBroadcaster(self.node)
        transform = TransformStamped()
        transform.header.stamp = self.node.get_clock().now().to_msg()
        transform.header.frame_id = 'odom'
        transform.child_frame_id = 'fake_yaw_base'
        transform.transform.rotation.w = 1.0
        broadcaster.sendTransform(transform)
        spin(self.node, 0.6)

    def publish_frame(self, stamp, points, status=None):
        # 状态先于数据送达（订阅回调顺序不保证，不能依赖同轮内先后）。
        if status is not None:
            self.status_pub.publish(status)
            spin(self.node, 0.05)
        self.cloud_pub.publish(make_cloud(stamp, points))
        spin(self.node, 0.25)
        return list(self.scans)

    def close(self):
        if self.process.poll() is None:
            os.killpg(self.process.pid, signal.SIGINT)
            try:
                self.process.wait(timeout=5)
            except subprocess.TimeoutExpired:
                os.killpg(self.process.pid, signal.SIGKILL)
                self.process.wait(timeout=5)
        self.node.destroy_node()
        rclpy.shutdown()
        self.log.close()
        self.gate_log.close()


def ground_and_obstacle_points(now_ns, expiry_offset_ns):
    """地面点（intensity=0，三个方向）+ 2 m 障碍点（离地 0.3 m）。"""
    points = []
    for angle in (-90, 0, 90):
        radians = math.radians(angle)
        points.append((math.cos(radians), math.sin(radians), 0.0, 0.0,
                       now_ns + expiry_offset_ns))
    for angle in (40, 45, 50):
        radians = math.radians(angle)
        points.append((2.0 * math.cos(radians), 2.0 * math.sin(radians), 0.3, 0.3,
                       now_ns + expiry_offset_ns))
    return points


def test_projection_geometry_and_expiry_propagation(tmp_path):
    chain = Chain(tmp_path, strict=False)
    try:
        now_ns = chain.node.get_clock().now().nanoseconds
        stamp = chain.node.get_clock().now().to_msg()
        # 参与返回 12.0 s 到期、地面证据 11.5 s 到期 → valid_until = 11.5 s。
        scans = chain.publish_frame(
            stamp, ground_and_obstacle_points(now_ns, int(2.0e9)),
            make_status(stamp, now_ns + int(1.5e9)))
        assert scans, 'shadow 模式应发布封装扫描'
        message = scans[-1]
        assert message.source == 'mapping_projection'
        assert message.ground_valid
        scan = message.scan
        assert scan.header.frame_id == 'fake_yaw_base'

        def nearby_ranges(degrees):
            index = int((math.radians(degrees) - scan.angle_min) / scan.angle_increment)
            return scan.ranges[max(0, index - 1):min(len(scan.ranges), index + 2)]

        for angle in (-90, 0, 90):
            assert all(math.isinf(value) for value in nearby_ranges(angle)), (
                f'{angle} 度的纯地面点被投影成了障碍: {nearby_ranges(angle)}')
        for angle in (40, 45, 50):
            assert abs(min(nearby_ranges(angle)) - 2.0) < 1e-3, '真实障碍被误删'
        valid_until_ns = (message.valid_until.sec * 1000000000
                          + message.valid_until.nanosec)
        assert abs(valid_until_ns - (now_ns + int(1.5e9))) < int(0.05e9), (
            'valid_until 应取参与返回与地面证据的最小值')
    finally:
        chain.close()


def test_strict_mode_rejects_expired_member_whole_frame(tmp_path):
    chain = Chain(tmp_path, strict=True)
    try:
        now_ns = chain.node.get_clock().now().nanoseconds
        stamp = chain.node.get_clock().now().to_msg()
        # 新鲜帧先证明链路正常。
        scans = chain.publish_frame(
            stamp, ground_and_obstacle_points(now_ns, int(2.0e9)),
            make_status(stamp, now_ns + int(1.5e9)))
        assert scans, '新鲜帧应发布'
        # 一个成员已到期：严格模式整帧拒绝（不能转成清空射线）。
        points = ground_and_obstacle_points(now_ns, int(2.0e9))
        x, y, z, intensity, _ = points[3]
        points[3] = (x, y, z, intensity, now_ns - 1)
        chain.scans.clear()
        rejected = chain.publish_frame(
            stamp, points, make_status(stamp, now_ns + int(1.5e9)))
        assert not rejected, '到期成员必须导致整帧拒绝，不得发布部分射线'
    finally:
        chain.close()


def test_partial_terrain_never_becomes_mapping_clearing_rays(tmp_path):
    chain = Chain(tmp_path, strict=True)
    try:
        now_ns = chain.node.get_clock().now().nanoseconds
        stamp = chain.node.get_clock().now().to_msg()
        status = make_status(stamp, now_ns+int(1.5e9), ground_valid=False)
        status.partial_output = status.output_valid = True
        status.unknown_bounds = [1., -.1, 1.2, .1]
        scans = chain.publish_frame(stamp, ground_and_obstacle_points(now_ns,int(2e9)),status)
        assert not scans, 'partial terrain must not authorize clearing rays through unknown cells'
    finally:
        chain.close()


def test_strict_mode_rejects_unpaired_status(tmp_path):
    chain = Chain(tmp_path, strict=True)
    try:
        now_ns = chain.node.get_clock().now().nanoseconds
        stamp = chain.node.get_clock().now().to_msg()
        # 不发布配对状态：严格模式拒绝整帧。
        frames = chain.publish_frame(
            stamp, ground_and_obstacle_points(now_ns, int(2.0e9)))
        assert not frames, '状态未配对必须整帧拒绝'
        # 新配对帧恢复；不能靠刷新旧帧越过 source_timeout。
        now_ns = chain.node.get_clock().now().nanoseconds
        stamp = chain.node.get_clock().now().to_msg()
        chain.scans.clear()
        ok = chain.publish_frame(
            stamp, ground_and_obstacle_points(now_ns, int(2.0e9)),
            make_status(stamp, now_ns + int(1.5e9)))
        assert ok, '配对后应恢复发布'
    finally:
        chain.close()


def test_data_before_status_waits_for_exact_pair(tmp_path):
    chain = Chain(tmp_path, strict=True)
    try:
        now_ns = chain.node.get_clock().now().nanoseconds
        stamp = chain.node.get_clock().now().to_msg()
        chain.cloud_pub.publish(make_cloud(
            stamp, ground_and_obstacle_points(now_ns, int(2e9))))
        spin(chain.node, 0.05)
        assert not chain.scans
        chain.status_pub.publish(make_status(stamp, now_ns + int(2e9)))
        spin(chain.node, 0.15)
        assert chain.scans
        assert chain.scans[-1].header.stamp == stamp
    finally:
        chain.close()


def test_scan_gate_queue_delay_rejects_at_forward(tmp_path):
    """A3.3 投影后扫描队列延迟注入：入队时新鲜（+0.1 s），驻留 0.3 s 后转发时已到期。"""
    gate_log = open(tmp_path / 'gate.log', 'w')
    process = subprocess.Popen(
        [sys.executable, str(GATE), '--ros-args', '-r', '__ns:=/gate_delay_test',
         '-r', 'expiring_in:=/gate_delay_test/expiring_raw',
         '-r', 'expiring_out:=/gate_delay_test/expiring_fwd',
         '-r', 'scan_out:=/gate_delay_test/scan',
         '-p', 'test_forward_delay_ms:=300'],
        stdout=gate_log, stderr=gate_log, start_new_session=True)
    rclpy.init()
    node = rclpy.create_node('gate_delay_test')

    def make_message(valid_until_ns, ground_valid=True):
        message = ExpiringLaserScan()
        message.source = 'mapping_projection'
        message.ground_valid = ground_valid
        message.valid_until.sec = int(valid_until_ns // 1000000000)
        message.valid_until.nanosec = int(valid_until_ns % 1000000000)
        message.diagnostic = 'ok'
        scan = LaserScan()
        scan.header.stamp = node.get_clock().now().to_msg()
        scan.header.frame_id = 'fake_yaw_base'
        scan.angle_min = -math.pi
        scan.angle_max = math.pi
        scan.angle_increment = math.radians(1.0)
        scan.range_min = 0.4
        scan.range_max = 6.0
        scan.ranges = [2.0] * 8
        message.scan = scan
        message.header = scan.header
        return message

    try:
        # 资源创建放 try 内：try 外抛错会跳过 finally，泄漏子进程污染同 domain 测试。
        forwarded_scans = []
        node.create_subscription(
            LaserScan, '/gate_delay_test/scan', forwarded_scans.append,
            qos_profile_sensor_data)
        publisher = node.create_publisher(
            ExpiringLaserScan, '/gate_delay_test/expiring_raw', qos_profile_sensor_data)
        spin(node, 0.5)
        now_ns = node.get_clock().now().nanoseconds
        # 入队时 +0.1 s 有效，驻留 0.3 s 后到期：不得转发。
        publisher.publish(make_message(now_ns + int(0.1e9)))
        spin(node, 0.6)
        assert not forwarded_scans, '队列驻留期间到期的扫描不得转发'
        # 长有效期：驻留后仍新鲜，正常转发。
        publisher.publish(make_message(now_ns + int(30.0e9)))
        spin(node, 0.6)
        assert forwarded_scans, '驻留后仍新鲜的扫描应转发'
    finally:
        if process.poll() is None:
            os.killpg(process.pid, signal.SIGINT)
            try:
                process.wait(timeout=5)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid, signal.SIGKILL)
                process.wait(timeout=5)
        node.destroy_node()
        rclpy.shutdown()
        gate_log.close()


def test_projection_rejects_after_tf_wait_delay(tmp_path, ):
    """A3.3 TF 等待延迟注入：TF 迟到 0.4 s，MessageFilter 延迟交付时成员已到期。"""
    log = open(tmp_path / 'projection_tf.log', 'w')
    args = ['--ros-args', '-r', '__ns:=/tf_delay_test',
            '-p', 'strict_validity:=true',
            '-r', 'cloud_in:=/tf_delay_test/terrain_map_ext',
            '-r', 'cloud_status_in:=/tf_delay_test/terrain_map_ext_status',
            '-r', 'scan_expiring_out:=/tf_delay_test/scan_expiring_raw']
    process = subprocess.Popen(
        [sys.executable, str(PROJECTION)] + args,
        stdout=log, stderr=log, start_new_session=True)
    rclpy.init()
    node = rclpy.create_node('tf_delay_test')
    # 不预发 TF：MessageFilter 先持有消息，等 TF 到达才交付。
    try:
        # 资源创建放 try 内：try 外抛错会跳过 finally，泄漏子进程污染同 domain 测试。
        scans = []
        node.create_subscription(
            ExpiringLaserScan, '/tf_delay_test/scan_expiring_raw', scans.append,
            qos_profile_sensor_data)
        cloud_pub = node.create_publisher(
            PointCloud2, '/tf_delay_test/terrain_map_ext', qos_profile_sensor_data)
        status_pub = node.create_publisher(
            TerrainCloudStatus, '/tf_delay_test/terrain_map_ext_status', 10)
        spin(node, 0.6)
        now_ns = node.get_clock().now().nanoseconds
        stamp = node.get_clock().now().to_msg()
        # 成员到期时刻 = now + 0.15 s；配对状态同帧。
        points = ground_and_obstacle_points(now_ns, int(0.15e9))
        status = make_status(stamp, now_ns + int(10.0e9))
        status_pub.publish(status)
        spin(node, 0.05)
        cloud_pub.publish(make_cloud(stamp, points))
        spin(node, 0.45)  # 超过成员有效期，但 TF 仍未发布
        assert not scans, 'TF 未就绪时不得发布扫描'

        # TF 现在才到达（迟到 0.4+ s）：MessageFilter 交付 → 成员已到期 → 严格拒绝。
        from geometry_msgs.msg import TransformStamped
        from tf2_ros import StaticTransformBroadcaster
        broadcaster = StaticTransformBroadcaster(node)
        transform = TransformStamped()
        transform.header.stamp = node.get_clock().now().to_msg()
        transform.header.frame_id = 'odom'
        transform.child_frame_id = 'fake_yaw_base'
        transform.transform.rotation.w = 1.0
        broadcaster.sendTransform(transform)
        spin(node, 0.6)
        assert not scans, 'TF 等待期间到期的成员必须整帧拒绝，不得发布射线'

        # 对照：长有效期成员 + TF 已就绪 → 正常发布。
        now_ns = node.get_clock().now().nanoseconds
        stamp = node.get_clock().now().to_msg()
        status = make_status(stamp, now_ns + int(10.0e9))
        status_pub.publish(status)
        spin(node, 0.05)
        cloud_pub.publish(make_cloud(stamp, ground_and_obstacle_points(now_ns, int(5.0e9))))
        spin(node, 0.5)
        assert scans, 'TF 就绪且成员新鲜时应发布'
    finally:
        if process.poll() is None:
            os.killpg(process.pid, signal.SIGINT)
            try:
                process.wait(timeout=5)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid, signal.SIGKILL)
                process.wait(timeout=5)
        node.destroy_node()
        rclpy.shutdown()
        log.close()


def test_scan_gate_rechecks_expiry_at_forward(tmp_path):
    gate_log = open(tmp_path / 'gate.log', 'w')
    process = subprocess.Popen(
        [sys.executable, str(GATE), '--ros-args', '-r', '__ns:=/gate_test',
         '-r', 'expiring_in:=/gate_test/expiring_raw',
         '-r', 'expiring_out:=/gate_test/expiring_fwd',
         '-r', 'scan_out:=/gate_test/scan'],
        stdout=gate_log, stderr=gate_log, start_new_session=True)
    rclpy.init()
    node = rclpy.create_node('gate_expiry_test')
    forwarded_scans = []
    forwarded_expiring = []
    node.create_subscription(
        ExpiringLaserScan, '/gate_test/expiring_fwd', forwarded_expiring.append,
        qos_profile_sensor_data)
    from sensor_msgs.msg import LaserScan
    node.create_subscription(
        LaserScan, '/gate_test/scan', forwarded_scans.append, qos_profile_sensor_data)
    publisher = node.create_publisher(
        ExpiringLaserScan, '/gate_test/expiring_raw', qos_profile_sensor_data)

    def make_message(valid_until_ns, ground_valid=True):
        message = ExpiringLaserScan()
        message.source = 'mapping_projection'
        message.ground_valid = ground_valid
        message.valid_until.sec = int(valid_until_ns // 1000000000)
        message.valid_until.nanosec = int(valid_until_ns % 1000000000)
        message.diagnostic = 'ok'
        scan = LaserScan()
        scan.header.stamp = node.get_clock().now().to_msg()
        scan.header.frame_id = 'fake_yaw_base'
        scan.angle_min = -math.pi
        scan.angle_max = math.pi
        scan.angle_increment = math.radians(1.0)
        scan.range_min = 0.4
        scan.range_max = 6.0
        scan.ranges = [2.0] * 8
        message.scan = scan
        message.header = scan.header
        return message

    try:
        spin(node, 0.5)
        now_ns = node.get_clock().now().nanoseconds
        # 新鲜且地面有效：转发。
        publisher.publish(make_message(now_ns + int(1.0e9)))
        spin(node, 0.3)
        assert forwarded_scans and forwarded_expiring, '新鲜封装扫描应转发'
        # 已到期：不转发。
        forwarded_scans.clear()
        forwarded_expiring.clear()
        publisher.publish(make_message(now_ns - 1))
        spin(node, 0.3)
        assert not forwarded_scans and not forwarded_expiring, '到期封装扫描不得转发'
        # 地面不可用：不转发。
        publisher.publish(make_message(now_ns + int(1.0e9), ground_valid=False))
        spin(node, 0.3)
        assert not forwarded_scans, '地面不可用的封装扫描不得转发'
        # 错误来源：拒绝。
        wrong = make_message(now_ns + int(1.0e9))
        wrong.source = 'unknown_node'
        publisher.publish(wrong)
        spin(node, 0.3)
        assert not forwarded_scans, '错误来源的封装扫描必须拒绝'
    finally:
        if process.poll() is None:
            os.killpg(process.pid, signal.SIGINT)
            try:
                process.wait(timeout=5)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid, signal.SIGKILL)
                process.wait(timeout=5)
        node.destroy_node()
        rclpy.shutdown()
        gate_log.close()
