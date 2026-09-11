"""实际 launch 的时钟透传：仿真健康消息必须使用 /clock，实车仍使用系统时间。"""
import os
import signal
import subprocess
import time

import pytest
import rclpy
from rosgraph_msgs.msg import Clock
from sentry_interfaces.msg import SensorHealth


@pytest.mark.parametrize('simulation', [False, True])
def test_launch_propagates_clock_to_health(simulation, tmp_path, monkeypatch):
    monkeypatch.setenv('ROS_DOMAIN_ID', '212')
    monkeypatch.setenv('ROS_LOCALHOST_ONLY', '1')
    rclpy.init(args=[])
    node = rclpy.create_node('pipeline_clock_fixture')
    publisher = node.create_publisher(Clock, '/clock', 10)
    messages = []
    subscription = node.create_subscription(SensorHealth, '/clock_test/health', messages.append, 10)
    log = (tmp_path/'pipeline.log').open('w')
    child = subprocess.Popen(['ros2', 'launch', 'sentry_sensor_pipeline', 'mid360_pipeline.launch.py',
        'use_sim_time:=' + str(simulation).lower(), 'output_health_topic:=/clock_test/health'],
        stdout=log, stderr=log, start_new_session=True)
    start = time.monotonic()
    try:
        while time.monotonic()-start < 3.0:
            assert child.poll() is None, '被测 launch 提前退出'
            seconds = 10.0 + time.monotonic()-start
            message = Clock()
            message.clock.sec = int(seconds)
            message.clock.nanosec = int((seconds-int(seconds))*1e9)
            publisher.publish(message)
            rclpy.spin_once(node, timeout_sec=.02)
        assert len(messages) >= 5, '未实际收到健康输出'
        stamps = [message.header.stamp.sec for message in messages[-5:]]
        if simulation:
            assert all(10 <= stamp < 20 for stamp in stamps), 'use_sim_time=true 未到达实际节点'
        else:
            assert all(stamp > 1_000_000_000 for stamp in stamps), '实车默认时钟被仿真污染'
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
