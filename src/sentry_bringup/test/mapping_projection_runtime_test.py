"""用真实投影节点检查 terrain 地面不会成为建图障碍。"""

import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import time

import pytest

os.environ['ROS_DOMAIN_ID'] = os.environ.get('SENTRY_MAPPING_TEST_DOMAIN_ID', '202')
os.environ['ROS_LOCALHOST_ONLY'] = '1'

import rclpy
from geometry_msgs.msg import TransformStamped
from lifecycle_msgs.msg import Transition
from lifecycle_msgs.srv import ChangeState
from nav_msgs.msg import OccupancyGrid
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import LaserScan, PointCloud2, PointField
from sensor_msgs_py.point_cloud2 import create_cloud
from std_msgs.msg import Header
from tf2_ros import StaticTransformBroadcaster


@pytest.mark.parametrize('fake_z', [-0.40412, -0.33690])
def test_terrain_ground_is_rejected_despite_lio_vertical_origin(tmp_path, fake_z):
    # terrain_map_ext 已落地，地面 z=0，intensity 是距地面高度。
    # Point-LIO 从 IMU 原点起算；inverted_520 静止时 fake_yaw_base.z=-0.40412。
    # 地面转换到 fake_yaw_base 后 z=+0.40412，不能再用该 z 代替离地高度。
    config = Path(__file__).parents[2] / 'sentry_localization/config/mapping_projection.yaml'
    log = open(tmp_path / 'projection.log', 'w')
    process = None
    rclpy.init()
    node = rclpy.create_node('mapping_projection_test')
    scans = []
    node.create_subscription(LaserScan, '/mapping_test/scan', scans.append, qos_profile_sensor_data)
    publisher = node.create_publisher(PointCloud2, '/mapping_test/terrain', qos_profile_sensor_data)
    broadcaster = StaticTransformBroadcaster(node)
    transform = TransformStamped()
    transform.header.stamp = node.get_clock().now().to_msg()
    transform.header.frame_id = 'odom'
    transform.child_frame_id = 'fake_yaw_base'
    transform.transform.translation.z = fake_z
    transform.transform.rotation.w = 1.0
    broadcaster.sendTransform(transform)

    fields = [PointField(name=name, offset=index * 4, datatype=PointField.FLOAT32, count=1)
              for index, name in enumerate(('x', 'y', 'z', 'intensity'))]
    points = []
    for angle in (-90, 0, 90):
        radians = math.radians(angle)
        points.append((math.cos(radians), math.sin(radians), 0.0, 0.0))
    for angle in (40, 45, 50):
        radians = math.radians(angle)
        points.append((2.0 * math.cos(radians), 2.0 * math.sin(radians), 0.3, 0.3))
    try:
        process = subprocess.Popen([
            'ros2', 'run', 'pointcloud_to_laserscan', 'pointcloud_to_laserscan_node',
            '--ros-args', '-r', '__node:=mapping_pointcloud_to_laserscan',
            '--params-file', str(config), '-r', 'cloud_in:=/mapping_test/terrain',
            '-r', 'scan:=/mapping_test/scan'], stdout=log, stderr=log, start_new_session=True)
        deadline = time.monotonic() + 8.0
        while time.monotonic() < deadline and len(scans) < 5:
            assert process.poll() is None, '投影节点意外退出'
            header = Header(stamp=node.get_clock().now().to_msg(), frame_id='odom')
            publisher.publish(create_cloud(header, fields, points))
            rclpy.spin_once(node, timeout_sec=0.05)
            time.sleep(0.02)
        assert scans, '未收到实际投影结果'
        scan = scans[-1]

        def nearby_ranges(degrees):
            index = int((math.radians(degrees) - scan.angle_min) / scan.angle_increment)
            return scan.ranges[max(0, index - 1):min(len(scan.ranges), index + 2)]

        for angle in (-90, 0, 90):
            assert all(math.isinf(value) for value in nearby_ranges(angle)), (
                f'{angle} 度的纯地面点被投影成了障碍: {nearby_ranges(angle)}')
        for angle in (40, 45, 50):
            assert abs(min(nearby_ranges(angle)) - 2.0) < 1e-4, '真实障碍被误删'
    finally:
        if process is not None and process.poll() is None:
            os.killpg(process.pid, signal.SIGINT)
            try:
                process.wait(timeout=5)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid, signal.SIGKILL)
                process.wait(timeout=5)
        node.destroy_node()
        rclpy.shutdown()
        log.close()


def stationary_map_after_empty_scan(tmp_path, with_gate=True):
    """同一静止位姿，先输入空扫描再输入有效扫描；也可运行无过滤器的对照。"""
    config = Path(__file__).parents[2] / 'sentry_localization/config/slam_toolbox_lio_mapping.yaml'
    gate = Path(__file__).parents[2] / 'sentry_sensor_pipeline/scripts/mapping_scan_gate.py'
    processes = []
    logs = []
    rclpy.init()
    node = rclpy.create_node('stationary_mapping_test')
    maps = []
    forwarded = []
    latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    node.create_subscription(OccupancyGrid, '/map', maps.append, latched)
    node.create_subscription(LaserScan, '/mapping/scan', forwarded.append, qos_profile_sensor_data)
    publisher = node.create_publisher(LaserScan, '/mapping_test/input', qos_profile_sensor_data)
    broadcaster = StaticTransformBroadcaster(node)
    transform = TransformStamped()
    transform.header.stamp = node.get_clock().now().to_msg()
    transform.header.frame_id = 'odom'
    transform.child_frame_id = 'fake_yaw_base'
    transform.transform.rotation.w = 1.0
    broadcaster.sendTransform(transform)

    def start(name, command):
        log = open(tmp_path / f'{name}.log', 'w')
        logs.append(log)
        processes.append(subprocess.Popen(command, stdout=log, stderr=log, start_new_session=True))

    def publish_for(duration, distance):
        deadline = time.monotonic() + duration
        while time.monotonic() < deadline:
            assert all(p.poll() is None for p in processes), '建图进程意外退出'
            scan = LaserScan()
            scan.header.stamp = node.get_clock().now().to_msg()
            scan.header.frame_id = 'fake_yaw_base'
            scan.angle_min = -math.pi
            scan.angle_max = math.pi
            scan.angle_increment = math.pi / 180.0
            scan.range_min = 0.4
            scan.range_max = 6.0
            scan.ranges = [distance] * 360
            publisher.publish(scan)
            rclpy.spin_once(node, timeout_sec=0.03)
            time.sleep(0.02)

    try:
        command = ['ros2', 'run', 'slam_toolbox', 'sync_slam_toolbox_node', '--ros-args',
                   '--params-file', str(config)]
        if not with_gate:
            command += ['-r', '/mapping/scan:=/mapping_test/input']
        start('slam', command)
        if with_gate:
            start('gate', [sys.executable, str(gate), '--ros-args',
                           '-r', 'scan_in:=/mapping_test/input', '-r', 'scan_out:=/mapping/scan'])
        deadline = time.monotonic() + 8.0
        while time.monotonic() < deadline and publisher.get_subscription_count() == 0:
            rclpy.spin_once(node, timeout_sec=0.05)
        assert publisher.get_subscription_count() > 0, '扫描消费节点未就绪'
        publish_for(2.0, math.inf)
        if with_gate:
            assert not forwarded, '空扫描进入了正式建图话题'
        publish_for(3.0, 2.0)
        if with_gate:
            assert forwarded and all(math.isfinite(v) for v in forwarded[-1].ranges)
        return (maps[-1].info.width, maps[-1].info.height) if maps else (0, 0)
    finally:
        for process in reversed(processes):
            if process.poll() is None:
                os.killpg(process.pid, signal.SIGINT)
                try:
                    process.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    os.killpg(process.pid, signal.SIGKILL)
                    process.wait(timeout=5)
        node.destroy_node()
        rclpy.shutdown()
        for log in logs:
            log.close()


def test_empty_startup_scan_does_not_poison_stationary_mapping(tmp_path):
    width, height = stationary_map_after_empty_scan(tmp_path)
    assert width > 0 and height > 0, '有效扫描恢复后，静止建图仍卡在空地图'


def test_saved_map_preserves_unknown_free_and_occupied_cells(tmp_path):
    # Humble 的 PGM 未知色是 205/255，默认 free=0.25 会在重载时把它判为空闲。
    # 验证现场保存命令的 free=0.196 能完整保留三类栅格和排列。
    rclpy.init()
    node = rclpy.create_node('map_roundtrip_test')
    qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    publisher = node.create_publisher(OccupancyGrid, '/map_io_test/input', qos)
    reloaded = []
    node.create_subscription(OccupancyGrid, '/map_io_test/reloaded', reloaded.append, qos)
    grid = OccupancyGrid()
    grid.header.frame_id = 'map'
    grid.header.stamp = node.get_clock().now().to_msg()
    grid.info.width = 3
    grid.info.height = 2
    grid.info.resolution = 0.05
    grid.info.origin.position.x = 1.2
    grid.info.origin.position.y = -0.3
    grid.info.origin.orientation.w = 1.0
    grid.data = [-1, 0, 100, 100, 0, -1]
    publisher.publish(grid)
    processes = []
    logs = []

    def start(label, command):
        log = open(tmp_path / f'{label}.log', 'w')
        logs.append(log)
        process = subprocess.Popen(command, stdout=log, stderr=log, start_new_session=True)
        processes.append(process)
        return process

    def wait(predicate, timeout=10.0):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if predicate():
                return
            rclpy.spin_once(node, timeout_sec=0.05)
        raise AssertionError('地图保存或重载超时')

    try:
        stem = tmp_path / 'roundtrip'
        saver = start('save', ['ros2', 'run', 'nav2_map_server', 'map_saver_cli',
                               '-t', '/map_io_test/input', '-f', str(stem),
                               '--free', '0.196', '--occ', '0.65', '--ros-args',
                               '-p', 'map_subscribe_transient_local:=true'])
        wait(lambda: saver.poll() is not None)
        assert saver.returncode == 0, '地图保存失败'
        start('load', ['ros2', 'run', 'nav2_map_server', 'map_server', '--ros-args',
                       '-r', '__node:=test_map_server', '-r', 'map:=/map_io_test/reloaded',
                       '-p', f'yaml_filename:={stem.with_suffix(".yaml")}'])
        client = node.create_client(ChangeState, '/test_map_server/change_state')
        wait(client.service_is_ready)
        for state_id in (Transition.TRANSITION_CONFIGURE, Transition.TRANSITION_ACTIVATE):
            request = ChangeState.Request()
            request.transition.id = state_id
            future = client.call_async(request)
            wait(future.done)
            assert future.result().success, '地图服务器未能激活'
        wait(lambda: bool(reloaded))
        assert list(reloaded[-1].data) == list(grid.data), '未知、空闲或占用语义在保存重载中改变'
        assert reloaded[-1].info.width == grid.info.width
        assert reloaded[-1].info.height == grid.info.height
    finally:
        for process in reversed(processes):
            if process.poll() is None:
                os.killpg(process.pid, signal.SIGINT)
                try:
                    process.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    os.killpg(process.pid, signal.SIGKILL)
                    process.wait(timeout=5)
        node.destroy_node()
        rclpy.shutdown()
        for log in logs:
            log.close()
