"""The real loam transform must preserve all non-geometric source bytes."""
import os
import signal
import struct
import subprocess
import time
from pathlib import Path

os.environ['ROS_DOMAIN_ID'] = os.environ.get('SENTRY_PROVENANCE_TEST_DOMAIN_ID', '221')

import rclpy
from ament_index_python.packages import get_package_prefix
from geometry_msgs.msg import TransformStamped
from sensor_msgs.msg import PointCloud2, PointField
from tf2_ros import StaticTransformBroadcaster


def test_loam_preserves_real_point_identity_and_integer_times(tmp_path):
    rclpy.init()
    node = rclpy.create_node('provenance_probe')
    log = open(tmp_path / 'loam.log', 'w')
    binary = Path(get_package_prefix('loam_interface')) / 'lib/loam_interface/loam_interface_node'
    process = subprocess.Popen([
        str(binary), '--ros-args', '-r', '__ns:=/provenance_probe',
        '-p', 'state_estimation_topic:=/provenance_probe/odom',
        '-p', 'registered_scan_topic:=/provenance_probe/unused_registered_cloud',
        '-p', 'registered_obstacle_topic:=/provenance_probe/cloud',
        '-p', 'registered_obstacle_output_topic:=/provenance_probe/registered_scan_obstacles',
        '-p', 'base_frame:=ground_test', '-p', 'lidar_frame:=imu_test'],
        stdout=log, stderr=log, start_new_session=True)
    try:
        received = []
        node.create_subscription(
            PointCloud2, '/provenance_probe/registered_scan_obstacles', received.append, 10)
        publisher = node.create_publisher(PointCloud2, '/provenance_probe/cloud', 10)
        broadcaster = StaticTransformBroadcaster(node)
        transform = TransformStamped()
        transform.header.frame_id = 'ground_test'
        transform.child_frame_id = 'imu_test'
        transform.transform.translation.z = 0.56412
        transform.transform.rotation.w = 1.0
        broadcaster.sendTransform(transform)
        message = PointCloud2()
        message.header.frame_id = 'camera_init'
        message.header.stamp = node.get_clock().now().to_msg()
        names = ('x', 'y', 'z', 'intensity', 'm_sec', 'm_nsec', 'frame_sec', 'frame_nsec',
                 'point_index', 'source_generation', 'interval_sec', 'interval_nsec', 't_sec', 't_nsec')
        for i, name in enumerate(names):
            kind = PointField.FLOAT32 if i < 4 else (
                PointField.INT32 if i in (4, 6, 10, 12) else PointField.UINT32)
            message.fields.append(PointField(name=name, offset=4*i, datatype=kind, count=1))
        message.height, message.width, message.point_step, message.row_step = 1, 1, 56, 56
        message.is_dense = True
        message.data = struct.pack('<ffffiIiIIIiIiI', 2.0, -0.3, -0.4, 7.0,
                                   1789277851, 123456789, 1789277851, 123400000,
                                   8127, 3, 1789277851, 123400000, 1789277852, 1)
        deadline = time.monotonic() + 3
        while not received and time.monotonic() < deadline:
            publisher.publish(message)
            rclpy.spin_once(node, timeout_sec=0.05)
        assert received, log.name
        actual = received[-1]
        assert actual.header.frame_id == 'odom'
        assert actual.header.stamp == message.header.stamp
        assert actual.fields == message.fields
        assert bytes(actual.data[12:]) == bytes(message.data[12:])
        x, y, z = struct.unpack('<fff', bytes(actual.data[:12]))
        assert abs(x - 2.0) < 1e-6 and abs(y + 0.3) < 1e-6
        assert abs(z - 0.16412) < 1e-6
    finally:
        if process.poll() is None:
            os.killpg(process.pid, signal.SIGINT)
        try:
            process.wait(timeout=5)
        except subprocess.TimeoutExpired:
            os.killpg(process.pid, signal.SIGKILL)
            process.wait(timeout=5)
        log.close()
        node.destroy_node()
        rclpy.shutdown()
