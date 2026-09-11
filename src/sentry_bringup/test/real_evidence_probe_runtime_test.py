"""在真实 DDS 图中区分只有订阅者、有发布者但无消息、以及真实推进数据。"""

import sys
from pathlib import Path
import time

import pytest

sys.path.insert(0, str(Path(__file__).parents[3]/'scripts'))
from real_evidence_probe import RawInputProbe


@pytest.mark.parametrize('scenario', ['subscribers_only', 'publishers_silent', 'frozen', 'valid'])
def test_raw_recording_readiness_requires_advancing_messages(monkeypatch, scenario):
    import rclpy
    from livox_ros_driver2.msg import CustomMsg
    from sensor_msgs.msg import Imu, PointCloud2
    from rclpy.qos import qos_profile_sensor_data

    monkeypatch.setenv('ROS_DOMAIN_ID', '203')
    monkeypatch.setenv('ROS_LOCALHOST_ONLY', '1')
    probe = RawInputProbe()
    node = rclpy.create_node('record_probe_fixture')
    pubs = []
    if scenario != 'subscribers_only':
        pubs = [node.create_publisher(kind, name, qos_profile_sensor_data)
                for name, kind in zip(probe.samples, (CustomMsg, PointCloud2, Imu, Imu))]
    frozen = node.get_clock().now().to_msg()
    try:
        end = time.monotonic()+1.2
        while time.monotonic() < end:
            if scenario in ('valid', 'frozen'):
                for publisher, kind in zip(pubs, (CustomMsg, PointCloud2, Imu, Imu)):
                    message = kind()
                    message.header.stamp = frozen if scenario == 'frozen' else node.get_clock().now().to_msg()
                    publisher.publish(message)
            probe.spin_once()
            time.sleep(.005)
        snapshot = probe.snapshot()
        assert snapshot['就绪'] is (scenario == 'valid'), snapshot
        if scenario == 'subscribers_only':
            assert all(row['发布者数'] == 0 for row in snapshot['话题'].values())
        elif scenario == 'publishers_silent':
            assert all(row['发布者数'] == 1 and row['数量'] == 0 for row in snapshot['话题'].values())
    finally:
        node.destroy_node()
        probe.close()
