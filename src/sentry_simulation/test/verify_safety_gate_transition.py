#!/usr/bin/env python3
"""独立仿真域中先运动、再注入桥健康故障、最后恢复，记录门延迟和 Gazebo 停止路程。"""
import argparse
import json
import math
import os
from pathlib import Path
import time


def analyze(records, events, fault):
    """联合检查时序、持续非零输入与真值，防止静止/陈旧样本伪造故障停车。"""
    failures, metrics = [], {}

    def require(ok, reason):
        if not ok:
            failures.append(reason)

    start, injected, restored, end = (events[key] for key in ('运动开始', '故障注入', '恢复开始', '结束'))
    require(start < injected < restored < end, '阶段顺序无效')

    def samples(name, low, high):
        return [sample for sample in records[name] if low <= sample['t'] < high]

    gt = samples('真值', start, end)
    if len(gt) < 50:
        return ['真值样本不足，不能判断停车'], metrics
    require(all(math.isfinite(s[key]) for s in gt for key in ('t', 'x', 'y', 'speed', 'age')),
            '真值包含非有限值')
    require(all(0 < b['t'] - a['t'] <= .25 for a, b in zip(gt, gt[1:])), '真值冻结、回退或中断')
    require(all(-.02 <= s['age'] <= .3 for s in gt), '真值接收时的测量年龄超出预算')
    moving = samples('真值', injected - .5, injected)
    require(len(moving) >= 10 and min((s['speed'] for s in moving), default=0) > .15,
            '故障前没有持续运动，启动即被阻断不能作为过程验证')
    inputs = samples('门输入', injected + .1, restored - .1)
    require(len(inputs) >= 20 and min((s['speed'] for s in inputs), default=0) > .4,
            '故障期间门输入没有持续非零，无法把停车归因于门')
    adapters = samples('坐标状态', injected + .1, restored - .1)
    require(len(adapters) >= 20 and all(s['healthy'] for s in adapters), '故障同时破坏了 adapter/TF')
    budget = 1.15 if fault == 'dropout' else .15
    outputs = samples('门输出', injected + budget, restored)
    require(len(outputs) >= 20 and all(s['speed'] < 1e-6 and s['spin'] < 1e-6 for s in outputs),
            '故障预算后门未持续归零')
    statuses = samples('门状态', injected + budget, restored)
    expected = 'bridge:stale' if fault == 'dropout' else 'bridge:unhealthy'
    require(len(statuses) >= 20 and all(not s['healthy'] and s['diagnostic'] == expected for s in statuses),
            '没有连续确认唯一故障为桥健康源')
    all_outputs = samples('门输出', start, end)
    for name in ('门输入', '门输出'):
        require(all(math.isfinite(s[key]) for s in samples(name, start, end)
                    for key in ('t', 'speed', 'spin')), name + '存在非有限值')
    require(bool(all_outputs) and max(s['speed'] for s in all_outputs) <= .350001 and
            all(s['spin'] < 1e-6 for s in all_outputs), '末级首轮速度限制未生效')
    fault_gt = samples('真值', injected, restored)
    tail = samples('真值', restored - .5, restored)
    require(len(tail) >= 10 and max((s['speed'] for s in tail), default=1) < .02,
            '故障后 Gazebo 车体未保持停止')
    if not fault_gt or not moving:
        return failures + ['缺少故障时刻附近的真值'], metrics

    # 从最后一个仍运动的样本后开始计稳定停止，避免把一帧瞬时零速度当作停止。
    last_moving = max((i for i, s in enumerate(fault_gt) if s['speed'] >= .02), default=-1)
    stopped = fault_gt[last_moving + 1:] if last_moving + 1 < len(fault_gt) else []
    require(bool(stopped) and restored - stopped[0]['t'] >= .5, '缺少至少 0.5 秒的连续停止证据')
    fault_out = samples('门输出', injected, restored)
    last_nonzero = max((i for i, s in enumerate(fault_out) if s['speed'] >= 1e-6), default=-1)
    zero = fault_out[last_nonzero + 1:] if last_nonzero + 1 < len(fault_out) else []
    path = [moving[-1]] + (fault_gt[:last_moving + 2] if stopped else fault_gt)
    metrics['门输出归零延迟秒'] = zero[0]['t'] - injected if zero else None
    metrics['真值稳定停止延迟秒'] = stopped[0]['t'] - injected if stopped else None
    metrics['故障至停止真值路程米'] = sum(math.hypot(b['x'] - a['x'], b['y'] - a['y'])
                                            for a, b in zip(path, path[1:]))
    metrics['故障前真值速度米每秒'] = sum(s['speed'] for s in moving) / len(moving)
    metrics['末级速度峰值米每秒'] = max((s['speed'] for s in all_outputs), default=0)
    require(metrics['故障至停止真值路程米'] < .65, '本低速仿真故障后的停止路程异常')
    recovery = samples('门输出', restored, end)
    resumed = [s for s in recovery if s['speed'] > .2]
    require(bool(resumed) and resumed[0]['t'] - restored >= .45, '恢复时未观察到恢复保持或未重新放行')
    recovery_gt = samples('真值', restored, end)
    recovered_distance = (math.hypot(recovery_gt[-1]['x'] - recovery_gt[0]['x'],
                                     recovery_gt[-1]['y'] - recovery_gt[0]['y']) if recovery_gt else 0)
    metrics['恢复后真值位移米'] = recovered_distance
    require(recovered_distance > .08, '恢复后车辆没有重新运动')
    return failures, metrics


class TransitionVerifier:
    def __init__(self, node):
        from geometry_msgs.msg import Twist
        from nav_msgs.msg import Odometry
        from rclpy.qos import qos_profile_sensor_data
        from sentry_interfaces.msg import SensorHealth, TfContractStatus
        from sentry_simulation.ground_truth_guard import GroundTruthGuard

        self.node, self.command, self.bridge_state = node, 0.0, 'healthy'
        self.bridge_pub = None
        self.records = {key: [] for key in ('真值', '门输入', '门输出', '门状态', '坐标状态')}
        self.guard = GroundTruthGuard(node, max_age_s=.3)
        self.cmd_pub = node.create_publisher(Twist, '/cmd_vel_nav2_result', 10)
        node.create_subscription(Odometry, '/sim/odometry_gt', self.on_gt, qos_profile_sensor_data)
        node.create_subscription(Twist, '/cmd_vel_sim', lambda m: self.on_velocity('门输入', m), 10)
        node.create_subscription(Twist, '/cmd_vel_safe_sim', lambda m: self.on_velocity('门输出', m), 10)
        node.create_subscription(SensorHealth, '/safety_gate/status', self.on_gate, 10)
        node.create_subscription(TfContractStatus, '/sentry_frame_adapter/status', self.on_adapter, 10)

    def now(self):
        return self.node.get_clock().now().nanoseconds * 1e-9

    def on_gt(self, message):
        self.guard.observe(message)
        stamp = message.header.stamp.sec + message.header.stamp.nanosec * 1e-9
        self.records['真值'].append({'t': stamp, 'wall_t': time.monotonic(), 'age': self.now() - stamp,
            'x': message.pose.pose.position.x, 'y': message.pose.pose.position.y,
            'speed': math.hypot(message.twist.twist.linear.x, message.twist.twist.linear.y)})

    def on_velocity(self, name, message):
        self.records[name].append({'t': self.now(), 'wall_t': time.monotonic(),
            'speed': math.hypot(message.linear.x, message.linear.y), 'spin': abs(message.angular.z)})

    def on_gate(self, message):
        self.records['门状态'].append({'t': self.now(), 'healthy': message.healthy and not message.degraded,
                                      'diagnostic': message.diagnostic})

    def on_adapter(self, message):
        self.records['坐标状态'].append({'t': self.now(), 'healthy': message.healthy and not (
            message.missing or message.stale or message.duplicate), 'diagnostic': message.diagnostic})

    def tick(self):
        import rclpy
        from geometry_msgs.msg import Twist
        from sentry_interfaces.msg import BridgeStatus

        if self.bridge_pub is not None and self.bridge_state != 'dropout':
            status = BridgeStatus()
            status.header.stamp = self.node.get_clock().now().to_msg()
            status.mode = BridgeStatus.MODE_SERIAL
            status.online, status.degraded = self.bridge_state == 'healthy', self.bridge_state != 'healthy'
            self.bridge_pub.publish(status)
        command = Twist()
        command.linear.x = self.command
        self.cmd_pub.publish(command)
        # 显式限频，不能因高频订阅令 spin_once 立刻返回而无限洪泛命令。
        deadline = time.monotonic() + .025
        while time.monotonic() < deadline:
            rclpy.spin_once(self.node, timeout_sec=max(0.0, deadline - time.monotonic()))

    def run_for(self, duration):
        start, wall_end = self.now(), time.monotonic() + duration * 5 + 8
        while self.now() - start < duration and time.monotonic() < wall_end:
            self.tick()
        if self.now() - start < duration:
            raise RuntimeError('仿真时钟停止或过慢，不能完成时序验证')
        ok, reason = self.guard.check()
        if not ok:
            raise RuntimeError(reason)

    def prepare(self):
        from rcl_interfaces.srv import GetParameters
        from sentry_interfaces.msg import BridgeStatus

        client = self.node.create_client(GetParameters, '/safety_gate/get_parameters')
        deadline = time.monotonic() + 60
        while not client.service_is_ready() and time.monotonic() < deadline:
            self.tick()
        if not client.service_is_ready():
            raise RuntimeError('仿真安全门参数服务缺失')
        expected = {'enabled': True, 'use_sim_time': True, 'require_bridge_status': True,
                    'require_frame_status': True, 'require_terrain': True,
                    'max_planar_speed_mps': .35, 'max_angular_speed_radps': 0.0,
                    'health_timeout_s': 1.0, 'recovery_hold_s': .5}
        future = client.call_async(GetParameters.Request(names=list(expected)))
        deadline = time.monotonic() + 5
        while not future.done() and time.monotonic() < deadline:
            self.tick()
        if not future.done():
            raise RuntimeError('无法取得安全门实际参数')
        actual = {}
        for key, value in zip(expected, future.result().values):
            actual[key] = value.bool_value if value.type == 1 else value.double_value if value.type == 3 else None
        if actual != expected:
            raise RuntimeError('需要启用 gate_require_bridge 与 legacy_nav_validation：' + str(actual))
        if self.node.get_publishers_info_by_topic('/sentry_bridge/status'):
            raise RuntimeError('已有桥状态发布者，拒绝叠加合成故障源')
        deadline = time.monotonic() + 5
        executor_ready = False
        while time.monotonic() < deadline:
            subscribers = self.node.get_subscriptions_info_by_topic('/cmd_vel_safe_sim')
            executor_ready = any(info.node_name == 'sim_chassis_executor' for info in subscribers)
            if executor_ready:
                break
            self.tick()
        if not executor_ready:
            raise RuntimeError('未找到连接门输出的仿真执行器')
        self.bridge_pub = self.node.create_publisher(BridgeStatus, '/sentry_bridge/status', 10)
        deadline = time.monotonic() + 60
        while time.monotonic() < deadline:
            self.tick()
            statuses = self.records['门状态']
            if (len(statuses) >= 50 and all(s['healthy'] for s in statuses[-50:]) and
                    self.guard.count >= 50 and self.guard.check()[0]):
                return actual
        raise RuntimeError('定位/地形/门未连续就绪，不能开始运动实验')


def main():
    import rclpy
    from rclpy.parameter import Parameter

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--fault', choices=('dropout', 'unhealthy'), default='dropout',
                        help='停发合成桥健康源，或持续发布不健康状态')
    parser.add_argument('--output', type=Path, required=True, help='完整时序与测量 JSON')
    args = parser.parse_args()
    if os.environ.get('ROS_LOCALHOST_ONLY') != '1':
        parser.error('仅允许 ROS_LOCALHOST_ONLY=1 的独立本机仿真域')
    rclpy.init(args=[])
    node = rclpy.create_node('verify_safety_gate_transition',
                             parameter_overrides=[Parameter('use_sim_time', value=True)])
    verifier = TransitionVerifier(node)
    report, events = {'故障类型': args.fault, '通过': False}, {}
    try:
        report['实际门参数'] = verifier.prepare()
        print('已连续就绪，开始末级 0.35 m/s 的运动阶段', flush=True)
        events['运动开始'], verifier.command = verifier.now(), .6
        verifier.run_for(2.0)
        events['故障注入'], verifier.bridge_state = verifier.now(), args.fault
        print('保持非零上游速度，注入桥健康故障并观察实际停车', flush=True)
        verifier.run_for(3.0)
        events['恢复开始'], verifier.bridge_state = verifier.now(), 'healthy'
        verifier.run_for(1.5)
        events['结束'] = verifier.now()
        failures, metrics = analyze(verifier.records, events, args.fault)
        report.update({'通过': not failures, '失败原因': failures, '测量': metrics})
    except (RuntimeError, ValueError) as error:
        report['失败原因'] = [str(error)]
    finally:
        verifier.command = 0.0
        deadline = time.monotonic() + .5
        while time.monotonic() < deadline:
            verifier.tick()
        report.update({'阶段时刻': events, '原始采样': verifier.records,
            '边界': 'force Gazebo 仿真与合成桥健康源；时延按 ROS 仿真时间，停止路程不代表实车舵轮底盘'})
        args.output.parent.mkdir(parents=True, exist_ok=True)
        args.output.write_text(json.dumps(report, ensure_ascii=False, indent=2) + '\n')
        node.destroy_node()
        rclpy.shutdown()
    print(json.dumps({k: v for k, v in report.items() if k != '原始采样'}, ensure_ascii=False, indent=2))
    return 0 if report['通过'] else 1


if __name__ == '__main__':
    raise SystemExit(main())
