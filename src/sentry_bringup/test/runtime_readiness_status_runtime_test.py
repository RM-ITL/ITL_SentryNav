"""真实 adapter/gate → 生产采集器 → 最终判定；其余系统证据由固定合法快照隔离。"""
import importlib.util
import copy
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import time

import pytest
from readiness_fixtures import make_bundle

ROOT = Path(__file__).resolve().parents[3]


def load_file(name, filename):
    spec = importlib.util.spec_from_file_location(name, Path(__file__).with_name(filename))
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


support = load_file('status_runtime_support', 'mapping_pipeline_runtime_test.py')
fixtures = load_file('status_readiness_fixtures', 'runtime_readiness_test.py')

from geometry_msgs.msg import TransformStamped, Twist
from sensor_msgs.msg import PointCloud2
from sentry_interfaces.msg import SensorHealth, BridgeStatus, HealthState


@pytest.mark.parametrize('case,ready,adapter_ready', [
    ('waiting', True, True), ('healthy', True, True),
    ('tf_missing', False, False), ('tf_stale', False, False),
    ('frame_missing', False, True), ('nonfinite', False, True),
    ('terrain_wrong_frame', False, True), ('gate_input_missing', False, True),
    ('new_state_silent', False, True), ('new_state_stale', False, True),
    ('new_state_unknown', False, True),
])
def test_actual_status_collection_distinguishes_idle_from_faults(tmp_path, case, ready, adapter_ready):
    os.environ['ROS_DOMAIN_ID'] = '218'
    os.environ['ROS_LOCALHOST_ONLY'] = '1'
    bundle = make_bundle(tmp_path, entry='first_trial/navigation', duration=3.5)
    support.OUT = tmp_path
    rt = support.Runtime(case)
    health_pubs = [rt.publisher(SensorHealth, topic)
                   for topic in ('/sensor/mid360/health', '/localization/status')]
    bridge_pub = rt.publisher(BridgeStatus, '/sentry_bridge/status')
    terrain_pubs = [rt.publisher(PointCloud2, topic) for topic in ('/terrain_map', '/terrain_map_ext')]
    cmd_pub = rt.publisher(Twist, '/cmd_vel_nav2_result')
    send_tf = [case != 'tf_missing']
    companion_case = case.startswith('new_state_')
    raw_states = rt.subscribe(HealthState, '/readiness/gate_state_raw', 10) if companion_case else []
    state_pub = rt.publisher(HealthState, '/safety_gate/status/state') if companion_case else None
    checker_started = [None]

    def publish():
        stamp = rt.stamp()
        if send_tf[0]:
            transform = TransformStamped()
            transform.header.stamp, transform.header.frame_id = stamp, 'fake_yaw_base'
            transform.child_frame_id, transform.transform.rotation.w = 'big_yaw_link', 1.0
            rt.dynamic.sendTransform(transform)
        for publisher in health_pubs:
            message = SensorHealth()
            message.header.stamp, message.healthy = stamp, True
            publisher.publish(message)
        bridge = BridgeStatus()
        bridge.header.stamp, bridge.mode, bridge.online = stamp, BridgeStatus.MODE_SERIAL, True
        bridge_pub.publish(bridge)
        for publisher in terrain_pubs:
            publisher.publish(rt.cloud([], stamp, frame='camera_init' if case == 'terrain_wrong_frame' else 'odom'))
        if case in ('healthy', 'nonfinite') or companion_case:
            command = Twist()
            command.linear.x = float('nan') if case == 'nonfinite' else 0.0
            cmd_pub.publish(command)
        if raw_states and state_pub is not None and case != 'new_state_silent':
            if case != 'new_state_stale' or checker_started[0] is None or time.monotonic()-checker_started[0] < 1.:
                state = copy.deepcopy(raw_states[-1])
                if case == 'new_state_unknown':
                    state.schema_version = 999
                state_pub.publish(state)

    checker = None
    try:
        rt.start('sentry_frame_adapter', 'cmd_vel_adapter_node', 'cmd_vel_adapter', extra=(
            '-r', 'cmd_vel:=/cmd_vel_gated'))
        gate_remaps = ('-r', '/safety_gate/status/state:=/readiness/gate_state_raw') if companion_case else ()
        rt.start('sentry_frame_adapter', 'safety_gate_node', 'safety_gate', extra=(
            '-r', 'cmd_vel_in:=' + ('/readiness/no_command' if case == 'gate_input_missing' else '/cmd_vel_gated'),
            '-r', 'cmd_vel_out:=/cmd_vel',
            '-r', 'sensor_health:=/sensor/mid360/health',
            '-r', 'localization_status:=/localization/status',
            '-r', 'frame_status:=' + ('/readiness/no_frame' if case == 'frame_missing' else '/sentry_frame_adapter/status'),
            '-r', 'bridge_status:=/sentry_bridge/status', '-p', 'require_bridge_status:=true',
            '-p', 'require_terrain:=true', '-p', 'max_planar_speed_mps:=0.35',
            '-p', 'max_angular_speed_radps:=0.0') + gate_remaps)
        rt.pump(1.0, publish)
        if case == 'tf_stale':
            send_tf[0] = False
            rt.pump(.8, publish)
        evidence = tmp_path / 'live_readiness.json'
        with (tmp_path / 'collector.log').open('w') as log:
            checker = subprocess.Popen([
                sys.executable, str(ROOT / 'src/sentry_bringup/scripts/check_runtime_readiness.py'),
                '--bundle', str(bundle), '--output', str(evidence)],
                stdout=log, stderr=log, start_new_session=True)
            checker_started[0] = time.monotonic()
            end = time.monotonic() + 15
            while checker.poll() is None and time.monotonic() < end:
                rt.pump(.03, publish)
            assert checker.poll() == 1, '隔离节点缺少完整系统，CLI 应输出失败报告而不是异常退出'
        live = json.loads(evidence.read_text())
        selected = {check['项目']: check['通过'] for check in live['检查']}
        gate_topic, adapter_topic = '/safety_gate/status', '/sentry_frame_adapter/status'
        assert selected[gate_topic + ' 运行状态'] is ready
        assert selected[adapter_topic + ' 运行状态'] is adapter_ready
        # 只替换真实采集到的两路状态，其他项目保持同一合法对照；整体判断须随状态改变。
        snapshot = fixtures.valid_snapshot()
        for topic in (gate_topic, adapter_topic):
            assert selected[topic], '状态本身必须频率/年龄/唯一发布者合格，才能归因于状态判定'
            snapshot['话题'][topic] = live['证据']['话题'][topic]
        checks = fixtures.readiness.evaluate(snapshot, required_radius=.41)
        assert all(check['通过'] for check in checks) is ready
        (tmp_path / 'isolated_judgment.json').write_text(json.dumps({
            '输入情形': case, '整体判定': all(check['通过'] for check in checks), '检查': checks,
            '边界': '两路状态来自真实节点和生产 CLI；其余证据为测试快照，不是完整导航预检通过'},
            ensure_ascii=False, indent=2) + '\n')
    finally:
        if checker is not None and checker.poll() is None:
            os.killpg(checker.pid, signal.SIGINT)
            try:
                checker.wait(timeout=3)
            except subprocess.TimeoutExpired:
                os.killpg(checker.pid, signal.SIGKILL)
                checker.wait(timeout=3)
        rt.close()
