"""Installed sensor/localization/mock-bridge producers with real DDS and synthetic inputs."""

import json
import os
from pathlib import Path
import sys
import time

import rclpy
from livox_ros_driver2.msg import CustomMsg, CustomPoint
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu, PointCloud2
from sentry_interfaces.msg import BridgeStatus, HealthState, SensorHealth

import mapping_pipeline_runtime_test as support
sys.path.insert(0, str(Path(__file__).parents[1] / 'scripts'))
import health_state_contract as contract


def test_installed_producers_publish_causes_matching_legacy_headers(tmp_path, monkeypatch):
    monkeypatch.setenv('ROS_DOMAIN_ID', '214')
    monkeypatch.setenv('ROS_LOCALHOST_ONLY', '1')
    support.OUT = tmp_path
    rt = support.Runtime('structured_producers')
    topics = {'/sensor/mid360/health': (SensorHealth, HealthState.COMPONENT_SENSOR),
              '/localization/status': (SensorHealth, HealthState.COMPONENT_LOCALIZATION),
              '/sentry_bridge/status': (BridgeStatus, HealthState.COMPONENT_BRIDGE)}
    legacy = {topic: rt.subscribe(kind, topic, 10) for topic, (kind, _) in topics.items()}
    states = {topic: rt.subscribe(HealthState, topic + '/state', 10) for topic in topics}
    custom = rt.publisher(CustomMsg, '/livox/lidar')
    cloud = rt.publisher(PointCloud2, '/livox/lidar/pointcloud')
    imu = rt.publisher(Imu, '/livox/imu')
    odom = rt.publisher(Odometry, '/aft_mapped_to_init')

    def pump(seconds, mode='valid'):
        end = time.monotonic() + seconds
        cloud_at, imu_at = 0., 0.
        while time.monotonic() < end:
            assert all(p.poll() is None for p in rt.processes)
            now = time.monotonic()
            stamp = rt.stamp()
            if mode != 'silent' and now >= imu_at:
                message = Imu()
                message.header.stamp, message.header.frame_id = stamp, 'livox_frame'
                message.linear_acceleration.z = float('nan') if mode == 'invalid' else 9.81
                imu.publish(message)
                imu_at = now + .003
            if mode != 'silent' and now >= cloud_at:
                message = CustomMsg()
                message.header.stamp, message.header.frame_id = stamp, 'mid360_frame'
                message.timebase = stamp.sec * 1_000_000_000 + stamp.nanosec
                message.points = [CustomPoint(x=1., offset_time=0), CustomPoint(x=1., offset_time=1_000_000)]
                message.point_num = 2
                custom.publish(message)
                cloud.publish(rt.cloud([(1., 0., 0., 0.)], stamp, 'mid360_frame'))
                pose = Odometry()
                pose.header.stamp, pose.header.frame_id = stamp, 'wrong_frame' if mode == 'invalid' else 'camera_init'
                pose.child_frame_id, pose.pose.pose.orientation.w = 'body', 1.
                odom.publish(pose)
                cloud_at = now + .05
            rclpy.spin_once(rt.node, timeout_sec=.001)

    phases = []
    try:
        rt.start('sentry_sensor_pipeline', 'mid360_pipeline_node', 'mid360_pipeline_node')
        rt.start('sentry_localization', 'pose_adapter_node', 'pose_adapter')
        rt.start('sentry_bridge', 'sentry_bridge_node', 'sentry_bridge', extra=('-p', 'mock_serial:=true'))
        rt.tf('big_yaw_link', 'mid360_imu_frame')
        pump(.8, 'silent')
        assert states['/sensor/mid360/health'][-1].flags & HealthState.INPUT_UNAVAILABLE
        assert states['/localization/status'][-1].flags == HealthState.INPUT_UNAVAILABLE
        assert states['/sentry_bridge/status'][-1].flags == HealthState.MOCK_LINK
        for mode, seconds in [('valid', 1.5), ('invalid', .4), ('valid', 1.5), ('silent', .8)]:
            pump(seconds, mode)
            sensor, localization = (states[topic][-1] for topic in ('/sensor/mid360/health', '/localization/status'))
            if mode == 'valid':
                assert sensor.healthy and sensor.flags == 0, sensor
                assert localization.healthy and localization.flags == 0, localization
            elif mode == 'invalid':
                assert sensor.flags & HealthState.INPUT_INVALID and not sensor.healthy
                assert localization.flags == HealthState.INPUT_INVALID and not localization.healthy
            else:
                assert sensor.flags & HealthState.INPUT_STALE and not sensor.healthy
                assert localization.flags == HealthState.INPUT_STALE and not localization.healthy
            phases.append({'phase': mode, 'sensor_flags': sensor.flags, 'localization_flags': localization.flags})
        matched = {}
        for topic, (_, component) in topics.items():
            def stamp_key(message):
                return message.header.stamp.sec, message.header.stamp.nanosec
            old = {stamp_key(message): message for message in legacy[topic]}
            pairs = 0
            for message in states[topic]:
                data = {name: getattr(message, name) for name in contract.FIELDS}
                assert contract.valid_state(data, component), data
                previous = old.get(stamp_key(message))
                if previous is None:
                    continue
                healthy = previous.online and not previous.degraded if isinstance(previous, BridgeStatus) else previous.healthy
                assert message.healthy == healthy and message.degraded == previous.degraded
                assert message.detail == previous.diagnostic
                pairs += 1
            assert pairs >= 10, (topic, pairs)
            matched[topic] = pairs
        (tmp_path / 'producer_states.json').write_text(json.dumps({'phases': phases, 'matching_header_pairs': matched}, indent=2))
    finally:
        rt.close()
