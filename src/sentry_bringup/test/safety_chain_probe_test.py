"""Reject false stopping evidence; no ROS/hardware required for the analyzer."""

from pathlib import Path
import sys

import pytest

sys.path.insert(0, str(Path(__file__).parents[3] / 'scripts'))
from safety_chain_probe import analyze


def evidence():
    records = {'gate': [], 'wire': [], 'gate_state': []}
    event = {'scenario': 'sensor_dropout', 'injected': 1., 'deadline': .6, 'fault_end': 2.,
             'recovery_started': 2., 'recovered': 3., 'minimum_hold': .44,
             'gate_flag': 4096, 'gate_source_field': 'stale_sources', 'gate_source_mask': 1}
    for i in range(151):
        t = i * .02
        moving = t < 1.4 or t >= 2.5
        for channel in ('gate', 'wire'):
            records[channel].append({'t': t, 'vx': .2 if moving else 0., 'vy': 0., 'wz': .3 if moving else 0.})
        records['gate_state'].append({'t': t, 'flags': 4096 if 1.4 <= t <= 2. else 0,
                                       'stale_sources': 1 if 1.4 <= t <= 2. else 0})
    return records, event


def test_complete_motion_fault_stop_recovery_reports_measured_delays():
    records, event = evidence()
    result = analyze(records, event)
    assert result['passed'], result
    assert result['metrics']['wire_zero_delay_s'] == pytest.approx(.4)
    assert result['metrics']['gate_recovery_delay_s'] == pytest.approx(.5)


@pytest.mark.parametrize('fault', ['no_baseline', 'late_stop', 'spin_bypass', 'nonfinite_wire',
                                  'no_wire', 'wrong_source', 'missing_reason', 'no_recovery', 'no_hold'])
def test_incomplete_or_wrong_safety_evidence_cannot_pass(fault):
    records, event = evidence()
    if fault == 'no_wire':
        records['wire'] = []
    elif fault in ('wrong_source', 'missing_reason'):
        for row in records['gate_state']:
            row['stale_sources' if fault == 'wrong_source' else 'flags'] = 2 if fault == 'wrong_source' else 0
    else:
        for row in records['wire']:
            if fault == 'no_baseline' and row['t'] < 1.:
                row.update(vx=0., wz=0.)
            if fault == 'late_stop' and 1.6 < row['t'] < 1.9:
                row['vx'] = .2
            if fault == 'spin_bypass' and 1.6 < row['t'] < 1.9:
                row['wz'] = .3
            if fault == 'nonfinite_wire' and 1.6 < row['t'] < 1.9:
                row['vx'] = float('nan')
            if fault == 'no_recovery' and row['t'] >= 2.:
                row.update(vx=0., wz=0.)
            if fault == 'no_hold' and row['t'] >= 2.:
                row.update(vx=.2, wz=.3)
    assert not analyze(records, event)['passed'], fault


@pytest.mark.parametrize('bypass', [True, False])
def test_actual_mode_must_match_scenario_through_entire_window(bypass):
    records, event = evidence()
    if bypass:
        event['scenario'] = 'nonfinite_bypass'
    else:
        for row in records['gate_state']:
            row['flags'] |= 512
    assert not analyze(records, event)['passed']
    for row in records['gate_state']:
        row['flags'] = (row['flags'] | 512) if bypass else (row['flags'] & ~512)
    assert analyze(records, event)['passed']
    records['gate_state'][100]['flags'] ^= 512
    assert not analyze(records, event)['passed']


def test_bypass_health_fault_must_preserve_motion_and_expose_mode():
    records, event = evidence()
    event.update(scenario='sensor_dropout_bypass', minimum_hold=0.)
    for channel in ('gate', 'wire'):
        for row in records[channel]:
            row.update(vx=.2, wz=.3)
    for row in records['gate_state']:
        row['flags'] |= 512
    assert analyze(records, event)['passed']
    for row in records['wire']:
        if 1.6 <= row['t'] <= 2.:
            row.update(vx=0., wz=0.)
    assert not analyze(records, event)['passed']
