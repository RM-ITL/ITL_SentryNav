"""实际节点拒绝无效输入，并验证供 Point-LIO 使用的 CustomMsg 输出。"""

import os
from pathlib import Path
import signal
import struct
import subprocess
import time

import pytest
import rclpy
from ament_index_python.packages import get_package_prefix
from livox_ros_driver2.msg import CustomMsg, CustomPoint
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu, PointCloud2, PointField
from sentry_interfaces.msg import SensorHealth


def executable():
    return str(Path(get_package_prefix('sentry_sensor_pipeline'))/'lib/sentry_sensor_pipeline/mid360_pipeline_node')


@pytest.mark.parametrize('parameter', [
    'expected_cloud_hz:=0.0', 'min_imu_hz:=-1.0', 'min_cloud_hz:=11.0',
    'max_measurement_age_s:=0.0', 'max_scan_span_s:=-0.1', 'max_future_s:=0.0',
    'window_s:=0.0', 'health_publish_hz:=0.0', 'expected_imu_hz:=.nan',
])
def test_invalid_parameters_fail_at_startup(parameter, monkeypatch):
    monkeypatch.setenv('ROS_LOCALHOST_ONLY', '1')
    monkeypatch.setenv('ROS_DOMAIN_ID', '206')
    result = subprocess.run([executable(), '--ros-args', '-p', parameter],
                            capture_output=True, text=True, timeout=5)
    assert result.returncode == 1, result.stderr


def test_bad_measurements_degrade_and_never_reach_protected_outputs(tmp_path, monkeypatch):
    monkeypatch.setenv('ROS_LOCALHOST_ONLY', '1')
    monkeypatch.setenv('ROS_DOMAIN_ID', '206')
    rclpy.init(args=[])
    node = rclpy.create_node('mid360_contract_test')
    pubs = [node.create_publisher(kind, name, qos_profile_sensor_data) for kind, name in [
        (CustomMsg, '/livox/lidar'), (PointCloud2, '/livox/lidar/pointcloud'), (Imu, '/livox/imu')]]
    received = {'custom': [], 'cloud': [], 'imu': [], 'health': []}
    subscriptions = []
    for key, kind, name in [('custom', CustomMsg, '/sensor/mid360/lidar'),
                            ('cloud', PointCloud2, '/sensor/mid360/cloud'),
                            ('imu', Imu, '/sensor/mid360/imu'),
                            ('health', SensorHealth, '/sensor/mid360/health')]:
        subscriptions.append(node.create_subscription(
            kind, name, received[key].append, 10 if key == 'health' else qos_profile_sensor_data))
    log = (tmp_path/'pipeline.log').open('w')
    child = subprocess.Popen([executable()], stdout=log, stderr=log, start_new_session=True)
    last_stamp = 0

    def stamp(header, value, frame):
        header.stamp.sec, header.stamp.nanosec = divmod(value, 10**9)
        header.frame_id = frame

    def pump(seconds, fault='', frozen=None):
        nonlocal last_stamp
        until, next_cloud = time.monotonic()+seconds, 0.0
        while time.monotonic() < until:
            assert child.poll() is None, (tmp_path/'pipeline.log').read_text()
            now = node.get_clock().now().nanoseconds
            imu = Imu()
            stamp(imu.header, now, 'livox_frame')
            imu.linear_acceleration.z = 1.0
            imu.angular_velocity.x = .02
            if fault == 'imu_nan':
                imu.angular_velocity.z = float('nan')
            if fault == 'imu_frame':
                imu.header.frame_id = 'wrong_frame'
            if fault == 'imu_frozen':
                stamp(imu.header, frozen, 'livox_frame')
            pubs[2].publish(imu)
            if time.monotonic() >= next_cloud:
                next_cloud = time.monotonic()+.04
                base = now-80_000_000
                value = base
                if fault.endswith('_zero'): value = 0
                if fault.endswith('_old'): value -= 2*10**9
                if fault.endswith('_future'): value += 2*10**9
                if fault.endswith('_frozen') or fault.endswith('_backward'):
                    value = frozen-(1 if fault.endswith('_backward') else 0)
                custom = CustomMsg()
                custom_value = value if fault.startswith('custom_') else base
                cloud_value = value if fault.startswith('cloud_') else base
                stamp(custom.header, custom_value, 'mid360_frame')
                custom.timebase = custom_value
                custom.points = [CustomPoint(x=1.0, offset_time=0),
                                 CustomPoint(x=2.0, offset_time=50_000_000)]
                custom.point_num = 2
                cloud = PointCloud2()
                stamp(cloud.header, cloud_value, 'mid360_frame')
                cloud.height, cloud.width = 1, 2
                cloud.point_step, cloud.row_step = 20, 40
                cloud.fields = [PointField(name=name, offset=i*4, datatype=7, count=1)
                                for i, name in enumerate(('x', 'y', 'z'))]
                cloud.fields.append(PointField(name='timestamp', offset=12, datatype=8, count=1))
                cloud.data = struct.pack('<fffdfffd', 1.0, 0.0, 0.0, float(cloud_value),
                                         2.0, 0.0, 0.0, float(cloud_value+50_000_000))
                if fault == 'custom_frame': custom.header.frame_id = 'wrong_frame'
                if fault == 'custom_empty': custom.points = []; custom.point_num = 0
                if fault == 'custom_count': custom.point_num = 3
                if fault == 'custom_base': custom.timebase += 100
                if fault == 'custom_offsets': custom.points[1].offset_time = 300_000_000
                if fault == 'custom_nan': custom.points[1].x = float('nan')
                if fault == 'cloud_frame': cloud.header.frame_id = 'wrong_frame'
                if fault == 'cloud_empty': cloud.width = 0; cloud.data = b''; cloud.row_step = 0
                if fault == 'cloud_layout': cloud.fields[0].offset = 1000
                pubs[0].publish(custom)
                pubs[1].publish(cloud)
                if not fault: last_stamp = value
            rclpy.spin_once(node, timeout_sec=.001)
            time.sleep(.002)

    cases = [
        ('custom_frame', 'custom'), ('custom_empty', 'custom'), ('custom_count', 'custom'),
        ('custom_base', 'custom'), ('custom_offsets', 'custom'), ('custom_nan', 'custom'),
        ('custom_zero', 'custom'), ('custom_old', 'custom'), ('custom_future', 'custom'),
        ('custom_frozen', 'custom'), ('custom_backward', 'custom'),
        ('cloud_frame', 'cloud'), ('cloud_empty', 'cloud'), ('cloud_layout', 'cloud'),
        ('cloud_zero', 'cloud'), ('cloud_old', 'cloud'), ('cloud_future', 'cloud'),
        ('cloud_frozen', 'cloud'), ('imu_nan', 'imu'), ('imu_frame', 'imu'), ('imu_frozen', 'imu'),
    ]
    try:
        pump(2.0)
        assert received['health'] and all(msg.healthy for msg in received['health'][-3:])
        assert received['custom'] and received['cloud'] and received['imu']
        assert received['imu'][-1].header.frame_id == 'mid360_imu_frame'
        assert received['imu'][-1].linear_acceleration.z == 1.0
        assert received['imu'][-1].angular_velocity.x == .02
        for fault, output in cases:
            fixed = last_stamp
            pump(.15, fault, fixed)
            before = len(received[output])
            received['health'].clear()
            pump(.45, fault, fixed)
            assert len(received[output]) == before, fault+' 被错误转发'
            assert len(received['health']) >= 2, fault+' 没有健康输出'
            assert all(not msg.healthy and msg.degraded for msg in received['health']), fault
            pump(.8)
            assert received['health'][-1].healthy, fault+' 后合法输入无法恢复'
    finally:
        if child.poll() is None:
            os.killpg(child.pid, signal.SIGINT)
        try:
            child.wait(timeout=5)
        except subprocess.TimeoutExpired:
            os.killpg(child.pid, signal.SIGKILL)
            child.wait(timeout=3)
        log.close()
        node.destroy_node()
        rclpy.shutdown()
