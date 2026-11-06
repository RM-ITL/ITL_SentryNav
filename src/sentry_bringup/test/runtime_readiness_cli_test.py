"""实际 rclpy 空域检查应生成明确失败证据，不能异常退出或把无数据当成成功。"""
import json
import os
from pathlib import Path
import subprocess
import sys
import time

from readiness_fixtures import make_bundle


def test_empty_graph_produces_a_readable_failed_report(tmp_path):
    script = Path(__file__).parents[1] / 'scripts/check_runtime_readiness.py'
    output = tmp_path / 'empty_graph.json'
    env = dict(os.environ, ROS_DOMAIN_ID='210', ROS_LOCALHOST_ONLY='1', ROS_LOG_DIR=str(tmp_path/'ros'))
    bundle = make_bundle(tmp_path)
    result = subprocess.run([sys.executable, str(script), '--bundle', str(bundle),
                             '--output', str(output)], env=env, text=True, capture_output=True, timeout=15)
    assert output.exists(), result.stderr
    assert result.returncode == 1, result.stdout + result.stderr
    report = json.loads(output.read_text())
    assert report['软件预检通过'] is False
    assert report['预算']['sample_window_s'] == 3.0
    assert report['模式'] == 'mapping' and report['仿真时钟'] is False
    assert report['证据']['话题'] == {}
    assert any(not check['通过'] and check['项目'] == '/odom' for check in report['检查'])


def test_native_tf_probe_distinguishes_identical_transforms_from_two_writers(tmp_path, monkeypatch):
    import rclpy
    from ament_index_python.packages import get_package_prefix
    from geometry_msgs.msg import TransformStamped
    from tf2_msgs.msg import TFMessage

    monkeypatch.setenv('ROS_DOMAIN_ID', '211')
    monkeypatch.setenv('ROS_LOCALHOST_ONLY', '1')
    output = tmp_path/'owners.json'
    executable = Path(get_package_prefix('sentry_bringup'))/'lib/sentry_bringup/tf_ownership_probe'
    assert executable.is_file(), 'TF 来源采样器尚未构建安装'
    rclpy.init(args=[])
    node = rclpy.create_node('two_tf_writers_test')
    publishers = [node.create_publisher(TFMessage, '/tf', 10) for _ in range(2)]
    child = subprocess.Popen([str(executable), str(output), '3'], stdout=subprocess.DEVNULL,
                             stderr=subprocess.PIPE, text=True)
    try:
        end = time.monotonic()+8
        while child.poll() is None and time.monotonic()<end:
            transform = TransformStamped()
            transform.header.stamp = node.get_clock().now().to_msg()
            transform.header.frame_id, transform.child_frame_id = 'odom', 'fake_yaw_base'
            transform.transform.rotation.w = 1.0
            for publisher in publishers:
                publisher.publish(TFMessage(transforms=[transform]))
            rclpy.spin_once(node, timeout_sec=.02)
        assert child.poll() == 0, 'TF 原生探针没有正常完成'
        report = json.loads(output.read_text())['odom->fake_yaw_base']
        assert report['来源数'] == 2
        assert report['来源可辨识'] is True
        assert len(set(report['来源GUID'])) == 2
    finally:
        if child.poll() is None:
            child.terminate()
            child.wait(timeout=3)
        node.destroy_node()
        rclpy.shutdown()
