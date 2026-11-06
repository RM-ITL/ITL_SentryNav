"""New structured decisions, old-producer compatibility, and contradiction refusal."""

import copy
import itertools
from pathlib import Path
import sys

import pytest

sys.path.insert(0, str(Path(__file__).parents[1] / 'scripts'))
import health_state_contract as contract
from runtime_readiness_test import FROZEN_SETTINGS, readiness, valid_snapshot


def state(component, flags=0, **changes):
    value = dict(schema_version=1, component=component, healthy=flags == 0, degraded=flags != 0,
                 flags=flags, required_sources=15 if component == contract.COMPONENT_GATE else 0,
                 missing_sources=0, stale_sources=0, unhealthy_sources=0,
                 source_frame='fake_yaw_base' if component == contract.COMPONENT_ADAPTER else '',
                 target_frame='big_yaw_link' if component == contract.COMPONENT_ADAPTER else '')
    value.update({'发布者数': 1, '数量': 100, '频率': 50., '接收年龄': .01,
                  '测量年龄': .02, '回退次数': 0, '合法': True})
    value.update(changes)
    return value


def attach(snapshot):
    for topic, component in contract.COMPANIONS.items():
        snapshot['话题'][topic]['结构状态'] = state(component)
        if component == contract.COMPONENT_GATE:
            snapshot['话题'][topic]['结构状态']['required_sources'] = 63
    snapshot['话题']['/sentry_bridge/status']['桥接模式'] = 1
    return snapshot


def test_constants_match_single_ros_interface_and_legacy_layouts_remain_fixed():
    root = Path(__file__).parents[3] / 'src/sentry_interfaces/msg'
    for line in (root / 'HealthState.msg').read_text().splitlines():
        if line.startswith(('uint8 ', 'uint16 ', 'uint32 ')) and '=' in line:
            name, value = line.split()[1].split('=')
            assert getattr(contract, name) == int(value)
    expected = {
        'SensorHealth': ['std_msgs/Header header', 'string sensor_name', 'bool healthy', 'bool degraded', 'string diagnostic'],
        'BridgeStatus': ['uint8 MODE_UNKNOWN=0', 'uint8 MODE_SERIAL=1', 'uint8 MODE_MOCK=2',
                         'std_msgs/Header header', 'uint8 mode', 'bool online', 'bool degraded', 'string diagnostic'],
        'TfContractStatus': ['std_msgs/Header header', 'string source_frame', 'string target_frame',
                             'bool healthy', 'bool missing', 'bool duplicate', 'bool stale', 'string diagnostic'],
    }
    for name, fields in expected.items():
        assert [line for line in (root / (name + '.msg')).read_text().splitlines()
                if line and not line.startswith('#')] == fields


def test_new_healthy_messages_ignore_all_human_diagnostic_wording():
    snapshot = attach(valid_snapshot())
    for row in snapshot['话题'].values():
        row['诊断'] = '文案可以任意修改，包括 cmd_vel_stale / bypass 等字样'
    checks = readiness.evaluate(snapshot, required_radius=.41)
    assert all(row['通过'] for row in checks), [row for row in checks if not row['通过']]


def test_old_producers_keep_existing_readiness_contract():
    assert all(row['通过'] for row in readiness.evaluate(valid_snapshot(), required_radius=.41))
    legacy = valid_snapshot()['话题']['/sentry_frame_adapter/status']
    legacy['诊断'] = 'unknown legacy string'
    assert readiness.adapter_readiness(legacy, FROZEN_SETTINGS) is None


@pytest.mark.parametrize('changed', [
    {'schema_version': 2}, {'schema_version': True}, {'component': 1}, {'flags': -1},
    {'flags': contract.UNKNOWN_FAULT}, {'flags': contract.BYPASS}, {'healthy': False},
    {'degraded': True}, {'flags': True}, {'source_frame': 'base_link'}, {'required_sources': 1},
    {'发布者数': 0}, {'发布者数': 2}, {'数量': 0}, {'接收年龄': .31}, {'测量年龄': -.01},
    {'测量年龄': float('nan')}, {'回退次数': 1}, {'合法': False}, {'频率': 0.},
])
def test_observed_invalid_companion_never_falls_back_to_fresh_legacy(changed):
    legacy = valid_snapshot()['话题']['/sentry_frame_adapter/status']
    legacy['结构状态'] = state(contract.COMPONENT_ADAPTER)
    legacy['结构状态'].update(changed)
    assert legacy['诊断'] == 'fresh'
    assert readiness.adapter_readiness(legacy, FROZEN_SETTINGS) is None


def test_waiting_command_is_distinct_from_gate_input_stale_and_mixed_faults():
    snapshot = attach(valid_snapshot())
    adapter = snapshot['话题']['/sentry_frame_adapter/status']
    adapter.update(健康=False, 过期=True, 诊断='localized text')
    adapter['结构状态'] = state(contract.COMPONENT_ADAPTER, contract.COMMAND_STALE)
    gate = snapshot['话题']['/safety_gate/status']
    gate.update(健康=False, 降级=True, 诊断='localized gate')
    gate['结构状态'] = state(contract.COMPONENT_GATE, contract.SOURCE_UNHEALTHY,
                            unhealthy_sources=contract.SOURCE_ADAPTER)
    assert readiness.adapter_readiness(adapter, FROZEN_SETTINGS) == '等待导航命令'
    assert readiness.gate_readiness(gate, adapter, settings=FROZEN_SETTINGS) == '等待导航命令'
    gate['结构状态']['flags'] |= contract.COMMAND_STALE
    assert readiness.gate_readiness(gate, adapter, settings=FROZEN_SETTINGS) is None
    gate['结构状态']['flags'] &= ~contract.COMMAND_STALE
    gate['结构状态']['unhealthy_sources'] |= contract.SOURCE_LOCALIZATION
    assert readiness.gate_readiness(gate, adapter, settings=FROZEN_SETTINGS) is None


def test_startup_hold_does_not_hide_recovery_or_bypass():
    snapshot = attach(valid_snapshot())
    adapter, gate = (snapshot['话题'][topic] for topic in ('/sentry_frame_adapter/status', '/safety_gate/status'))
    gate.update(健康=False, 降级=True)
    gate['结构状态'] = state(contract.COMPONENT_GATE, contract.STARTUP_INHIBIT)
    assert readiness.gate_readiness(gate, adapter, True, FROZEN_SETTINGS) == '健康'
    assert readiness.gate_readiness(gate, adapter, False, FROZEN_SETTINGS) is None
    for extra in (contract.RECOVERY_HOLD, contract.BYPASS, contract.SOURCE_STALE):
        gate['结构状态']['flags'] = contract.STARTUP_INHIBIT | extra
        if extra == contract.SOURCE_STALE:
            gate['结构状态']['stale_sources'] = contract.SOURCE_LOCALIZATION
        assert readiness.gate_readiness(gate, adapter, True, FROZEN_SETTINGS) is None


def test_gate_missing_or_conflicting_source_masks_are_rejected():
    base = state(contract.COMPONENT_GATE, contract.SOURCE_UNHEALTHY,
                 unhealthy_sources=contract.SOURCE_ADAPTER)
    assert contract.valid_state(base, contract.COMPONENT_GATE)
    for changes in ({'unhealthy_sources': 0}, {'missing_sources': 4}, {'required_sources': 1},
                    {'required_sources': 255}, {'flags': 0}, {'healthy': True}, {'degraded': False}):
        candidate = dict(base, **changes)
        assert not contract.valid_state(candidate, contract.COMPONENT_GATE), changes


def test_source_faults_never_disappear_from_new_gate_state():
    # Cover all source subsets and three disjoint failure verdicts; no text parsing.
    for mask in range(1, 64):
        for flag, field in ((contract.SOURCE_MISSING, 'missing_sources'),
                            (contract.SOURCE_STALE, 'stale_sources'),
                            (contract.SOURCE_UNHEALTHY, 'unhealthy_sources')):
            message = state(contract.COMPONENT_GATE, flag, required_sources=63, **{field: mask})
            assert contract.valid_state(message, contract.COMPONENT_GATE)
            message['healthy'] = True
            assert not contract.valid_state(message, contract.COMPONENT_GATE)


def test_all_gate_output_modes_have_unambiguous_health_and_observable_causes():
    for enabled, hold_ready, inhibit, fresh, finite, failed in itertools.product((False, True), repeat=6):
        safe = fresh and finite
        instantaneous = safe and not failed
        held = instantaneous and hold_ready
        allowed = (held if enabled else True) and not inhibit and safe
        flags = (0 if fresh else contract.COMMAND_STALE) | (0 if finite else contract.COMMAND_INVALID)
        flags |= 0 if enabled else contract.BYPASS
        flags |= contract.STARTUP_INHIBIT if inhibit else 0
        flags |= contract.SOURCE_UNHEALTHY if failed else 0
        flags |= contract.RECOVERY_HOLD if instantaneous and not held else 0
        message = state(contract.COMPONENT_GATE, flags, healthy=allowed, degraded=not allowed,
                        unhealthy_sources=4 if failed else 0)
        assert contract.valid_state(message, contract.COMPONENT_GATE), message


def test_contradictory_legacy_booleans_cannot_override_new_health():
    snapshot = attach(valid_snapshot())
    for topic, component in contract.COMPANIONS.items():
        row = copy.deepcopy(snapshot['话题'][topic])
        limits = FROZEN_SETTINGS['topics'][topic]
        assert contract.compatible_state(row, component, limits)
        if component == contract.COMPONENT_BRIDGE:
            row['在线'] = False
        else:
            row['健康'] = False
        assert contract.compatible_state(row, component, limits) is None


@pytest.mark.parametrize('payload', [None, [], 'invalid', {}, True])
def test_malformed_state_is_a_failed_check_not_an_exception(payload):
    snapshot = valid_snapshot()
    snapshot['话题']['/safety_gate/status']['结构状态'] = payload
    checks = readiness.evaluate(snapshot, required_radius=.41)
    assert not all(row['通过'] for row in checks)
