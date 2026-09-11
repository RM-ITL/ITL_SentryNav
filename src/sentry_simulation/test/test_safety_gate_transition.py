"""停车判据必须拒绝启动静止、上游停发、陈旧真值及门/车体未停止等反例。"""
import importlib.util
from pathlib import Path

import pytest

spec = importlib.util.spec_from_file_location('safety_transition',
    Path(__file__).with_name('verify_safety_gate_transition.py'))
module = importlib.util.module_from_spec(spec)
spec.loader.exec_module(module)


def evidence():
    records = {key: [] for key in ('真值', '门输入', '门输出', '门状态', '坐标状态')}
    events = {'运动开始': 0, '故障注入': 2, '恢复开始': 5, '结束': 6.5}
    x = 0.0
    for index in range(326):
        t = index * .02
        allowed = t < 3 or t >= 5.5
        speed = .35 if t < 3.1 or t >= 5.6 else 0.0
        x += speed * .02
        records['真值'].append({'t': t, 'x': x, 'y': 0.0, 'speed': speed, 'age': .01})
        records['门输入'].append({'t': t, 'speed': .6, 'spin': 0.0})
        records['门输出'].append({'t': t, 'speed': .35 if allowed else 0.0, 'spin': 0.0})
        records['门状态'].append({'t': t, 'healthy': allowed,
            'diagnostic': 'speed_limited:ok' if allowed else ('bridge:stale' if t < 5 else 'recovery_hold')})
        records['坐标状态'].append({'t': t, 'healthy': True})
    return records, events


def test_valid_motion_fault_stop_and_recovery():
    records, events = evidence()
    failures, metrics = module.analyze(records, events, 'dropout')
    assert not failures
    assert metrics['门输出归零延迟秒'] == pytest.approx(1.0)
    assert metrics['真值稳定停止延迟秒'] == pytest.approx(1.1)
    assert .37 < metrics['故障至停止真值路程米'] < .4


@pytest.mark.parametrize('fault', ['initially_stopped', 'input_stopped', 'tf_fault',
                                  'gate_not_stopped', 'body_not_stopped', 'stale_truth', 'no_hold'])
def test_false_stop_evidence_is_rejected(fault):
    records, events = evidence()
    if fault == 'initially_stopped':
        for sample in records['真值']:
            if sample['t'] < 2:
                sample['speed'] = 0.0
    elif fault == 'input_stopped':
        for sample in records['门输入']:
            if 2 < sample['t'] < 5:
                sample['speed'] = 0.0
    elif fault == 'tf_fault':
        for sample in records['坐标状态']:
            if sample['t'] > 2:
                sample['healthy'] = False
    elif fault in ('gate_not_stopped', 'body_not_stopped'):
        for sample in records['门输出' if fault == 'gate_not_stopped' else '真值']:
            if 3.15 < sample['t'] < 5:
                sample['speed'] = .2
    elif fault == 'stale_truth':
        for sample in records['真值']:
            if sample['t'] > 2:
                sample['t'] = 2.0
    elif fault == 'no_hold':
        for sample in records['门输出']:
            if sample['t'] >= 5:
                sample['speed'] = .35
    failures, _ = module.analyze(records, events, 'dropout')
    assert failures, '无效的过程证据被判成通过'
