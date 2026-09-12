#!/usr/bin/env python3
"""用 launch 进程事件和实际 ROS 状态验收 mock/主链无输入场景。"""

import argparse
from datetime import datetime
import json
import math
import os
from pathlib import Path
import re
import subprocess
import time


class Contract:
    def __init__(self, required_processes, required_topics=()):
        self.required = set(required_processes)
        self.started = {}
        self.topics = {topic: {'count': 0, 'first': None, 'last': None, 'arrival': None}
                       for topic in required_topics}
        self.errors = []
        self.ending = False

    def start(self, name, pid):
        name = re.sub(r'-\d+$', '', name)
        if name in self.required and name in self.started:
            self.errors.append('重复进程：'+name)
        self.started.setdefault(name, []).append(pid)

    def exited(self, name, code):
        name = re.sub(r'-\d+$', '', name)
        if not self.ending and (name in self.required or code != 0):
            self.errors.append(f'必需进程提前退出：{name}，退出码 {code}')

    def observe(self, topic, stamp, valid=True):
        item = self.topics[topic]
        if not valid or stamp <= 0 or (item['last'] is not None and stamp <= item['last']):
            reason = topic+' 状态非法或测量戳未推进'
            if reason not in self.errors:
                self.errors.append(reason)
        item['count'] += 1
        item['first'] = stamp if item['first'] is None else item['first']
        item['last'] = stamp
        item['arrival'] = time.monotonic()

    def finish(self):
        errors = list(self.errors)
        missing = self.required-set(self.started)
        if missing:
            errors.append('缺少必需进程：'+', '.join(sorted(missing)))
        for topic, item in self.topics.items():
            if item['count'] < 3 or item['last'] <= item['first'] or time.monotonic()-item['arrival'] > 1:
                errors.append(topic+' 缺少持续、新鲜且时间推进的状态')
        return {'passed': not errors, 'errors': errors, 'processes': self.started, 'topics': self.topics}


def run_launch(description, contract, duration, spin=lambda: None):
    """测试与生产使用同一个 launch 事件监视器；仅回收本次 LaunchService 的进程。"""
    from launch import LaunchDescription, LaunchService
    from launch.actions import EmitEvent, OpaqueFunction, RegisterEventHandler, TimerAction
    from launch.event_handlers import OnProcessExit, OnProcessStart
    from launch.events import Shutdown
    begin = time.monotonic()

    def on_start(event, context):
        contract.start(event.process_name, event.pid)

    def on_exit(event, context):
        contract.exited(event.process_name, event.returncode)
        if contract.errors and not contract.ending:
            contract.ending = True
            return [EmitEvent(event=Shutdown(reason=contract.errors[-1]))]

    def tick(context):
        spin()
        if contract.errors or time.monotonic()-begin >= duration:
            contract.ending = True
            return [EmitEvent(event=Shutdown(reason='smoke observation complete'))]
        return [TimerAction(period=.02, actions=[OpaqueFunction(function=tick)])]

    service = LaunchService(noninteractive=True)
    service.include_launch_description(LaunchDescription([
        RegisterEventHandler(OnProcessStart(on_start=on_start)),
        RegisterEventHandler(OnProcessExit(on_exit=on_exit)),
        *description.entities,
        TimerAction(period=.02, actions=[OpaqueFunction(function=tick)]),
    ]))
    code = service.run()
    if code != 0 or not contract.ending:
        contract.errors.append(f'启动器异常结束：{code}')
    # freshness 必须按观测结束时刻判断，不能把正常关停耗时计入采样窗口。
    return code


def business_nodes(names):
    return {name for name in names if name != 'itl_launch_smoke_observer'
            and not name.startswith('_ros2cli_daemon_')}


class Observer:
    def __init__(self, scene):
        import rclpy
        from rclpy.signals import SignalHandlerOptions
        from sentry_interfaces.msg import BridgeStatus, SensorHealth, TfContractStatus
        from geometry_msgs.msg import Twist
        self.rclpy = rclpy
        rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
        self.node = rclpy.create_node('itl_launch_smoke_observer')
        self.scene = scene
        self.zero_count = 0
        self.zero_arrival = None
        self.required_nodes = {'robot_state_publisher', 'sentry_bridge'}
        topics = {'/sentry_bridge/status': BridgeStatus, '/sentry_frame_adapter/status': TfContractStatus}
        processes = {'robot_state_publisher', 'sentry_bridge_node', 'frame_publisher_node', 'twist_transformer_node'}
        if scene == 'main':
            topics.update({'/sensor/mid360/health': SensorHealth, '/localization/status': SensorHealth,
                           '/safety_gate/status': SensorHealth})
            processes = {'robot_state_publisher', 'sentry_bridge_node', 'mid360_pipeline_node',
                         'pointlio_mapping', 'pose_adapter_node', 'cmd_vel_adapter_node', 'safety_gate_node',
                         'controller_server', 'planner_server', 'bt_navigator', 'map_server',
                         'loam_interface_node', 'terrainAnalysis', 'terrainAnalysisExt', 'static_transform_publisher'}
            self.required_nodes.update({'mid360_pipeline_node', 'point_lio', 'pose_adapter',
                                        'cmd_vel_adapter', 'safety_gate', 'controller_server',
                                        'planner_server', 'bt_navigator'})
        else:
            self.required_nodes.update({'frame_publisher_node', 'twist_transformer_node'})
        self.contract = Contract(processes, topics)
        self.subscriptions = [self.node.create_subscription(kind, topic,
            lambda message, name=topic: self.receive(name, message), 20) for topic, kind in topics.items()]
        if scene == 'main':
            self.subscriptions.append(self.node.create_subscription(Twist, '/cmd_vel', self.velocity, 20))
        deadline = time.monotonic()+.5
        while time.monotonic() < deadline:
            rclpy.spin_once(self.node, timeout_sec=.02)
        others = business_nodes(self.node.get_node_names())
        occupied = [topic for topic in ('/odom', '/cmd_vel', '/livox/lidar', '/livox/imu')
                    if self.node.count_publishers(topic)]
        if others or occupied:
            self.close()
            raise RuntimeError('验证域已有业务节点/发布者，拒绝启动重复链：'+', '.join(sorted(others)+occupied))

    def receive(self, topic, message):
        stamp = message.header.stamp.sec*10**9+message.header.stamp.nanosec
        valid = True
        if topic == '/sentry_bridge/status':
            valid = message.mode == message.MODE_MOCK and not message.online and message.degraded
        if topic == '/safety_gate/status':
            valid = not message.healthy and message.diagnostic.startswith('startup_inhibit:')
        self.contract.observe(topic, stamp, valid)

    def velocity(self, message):
        values = [getattr(vector, axis) for vector in (message.linear, message.angular) for axis in ('x', 'y', 'z')]
        if any(not math.isfinite(value) or value != 0 for value in values):
            if '无输入主链输出非零速度' not in self.contract.errors:
                self.contract.errors.append('无输入主链输出非零速度')
        self.zero_count += 1
        self.zero_arrival = time.monotonic()

    def spin(self):
        for _ in range(24):
            self.rclpy.spin_once(self.node, timeout_sec=0)
        # 每轮保存观测窗口内的结果，正常关闭节点后不再重新采样。
        self.result = self.contract.finish()
        missing = self.required_nodes-set(self.node.get_node_names())
        if missing:
            self.result['errors'].append('缺少 ROS 节点：'+', '.join(sorted(missing)))
        if self.scene == 'main' and (self.zero_count < 3 or time.monotonic()-self.zero_arrival > 1):
            self.result['errors'].append('缺少持续零速输出')
        if self.scene == 'main':
            self.result['zero_commands'] = {'count': self.zero_count,
                'all_zero': '无输入主链输出非零速度' not in self.contract.errors,
                'last_arrival': self.zero_arrival}
        self.result['passed'] = not self.result['errors']

    def close(self):
        self.node.destroy_node()
        self.rclpy.shutdown()


def installed_launch(name, root):
    from ament_index_python.packages import get_package_share_directory
    share = Path(get_package_share_directory('sentry_bringup')).absolute()
    if share != root/'install/sentry_bringup/share/sentry_bringup':
        raise RuntimeError('sentry_bringup 不是本工作区安装，请重新构建并 source')
    installed = share/'launch'/name
    source = root/'src/sentry_bringup/launch'/name
    if installed.read_bytes() != source.read_bytes():
        raise RuntimeError('安装入口与源码不一致，请重新构建；不能让旧入口忽略关闭硬件的参数')
    return installed


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--scene', choices=('mock', 'main'), default='mock')
    parser.add_argument('--duration', type=float, default=10)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    if not math.isfinite(args.duration) or args.duration < 3:
        parser.error('观测时间必须是至少 3 秒的有限数')
    os.environ['ROS_DOMAIN_ID'] = os.environ.get('SENTRY_VERIFY_DOMAIN_ID', '223')
    os.environ['ROS_LOCALHOST_ONLY'] = '1'
    from launch import LaunchDescription
    from launch.actions import IncludeLaunchDescription
    from launch.launch_description_sources import PythonLaunchDescriptionSource
    root = Path(__file__).resolve().parents[1]
    observer = None
    report = {'scene': args.scene, 'started_at': datetime.now().astimezone().isoformat(),
              'scope': '历史 mock 存活与状态推进' if args.scene == 'mock' else
                       'competition 无输入加载/接线/启动保持；不证明有输入定位、导航或完整仿真',
              'workspace': str(root), 'passed': False}
    report['ros_domain_id'] = int(os.environ['ROS_DOMAIN_ID'])
    report['ros_localhost_only'] = True
    try:
        report['git_head'] = subprocess.check_output(['git', '-C', str(root), 'rev-parse', 'HEAD'], text=True).strip()
        report['git_dirty'] = bool(subprocess.check_output(['git', '-C', str(root), 'status', '--porcelain'], text=True).strip())
        name = 'sim_nav.launch.py' if args.scene == 'mock' else 'competition.launch.py'
        launch_path = installed_launch(name, root)
        observer = Observer(args.scene)
        launch_args = {'use_serial': 'false', 'mock_serial': 'true', 'use_odin': 'false'}
        if args.scene == 'main':
            launch_args.update({'start_livox_driver': 'false', 'startup_inhibit': 'true',
                                'legacy_nav_validation': 'true', 'robot_radius': '0.42', 'use_rviz': 'false'})
        description = LaunchDescription([IncludeLaunchDescription(PythonLaunchDescriptionSource(
            str(launch_path)),
            launch_arguments=launch_args.items())])
        run_launch(description, observer.contract, args.duration, observer.spin)
        report.update(getattr(observer, 'result', {'passed': False, 'errors': ['未取得观测']}))
        report['errors'] = list(dict.fromkeys(report['errors']+observer.contract.errors))
        report['passed'] = not report['errors']
    except (OSError, RuntimeError, ValueError) as error:
        report.update({'passed': False, 'errors': [str(error)]})
    finally:
        if observer is not None:
            observer.close()
        report['finished_at'] = datetime.now().astimezone().isoformat()
        args.output.parent.mkdir(parents=True, exist_ok=True)
        args.output.write_text(json.dumps(report, ensure_ascii=False, indent=2)+'\n')
    print(json.dumps(report, ensure_ascii=False, indent=2))
    return 0 if report['passed'] else 1


if __name__ == '__main__':
    raise SystemExit(main())
