#!/usr/bin/env python3
"""Installed first-trial chain with a blocked bridge publisher; PTY only."""
import json
import os
from pathlib import Path
import sys
import signal
import time

import pytest

WORKSPACE = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(WORKSPACE / 'scripts'))
from safety_chain_probe import Harness, magnitude
from sentry_interfaces.msg import BridgeStatus


class BlockedChain(Harness):
    def spawn(self, role):
        if role == 'bridge':
            shim = Path(os.environ['SENTRY_BRIDGE_PUBLISH_BLOCKER']).resolve()
            assert shim.is_file()
            self.child_env[role] = dict(os.environ, LD_PRELOAD=str(shim),
                SENTRY_TEST_BLOCK_TOPIC=self.namespace + '/bridge_status',
                SENTRY_TEST_BLOCK_DIRECTORY=str(self.output))
        super().spawn(role)


def stopped(h, start, end):
    rows = [r for r in h.records['wire'] if start <= r['t'] <= end]
    assert len(rows) >= 10, 'missing wire stopping evidence'
    assert all(magnitude(r) <= 1e-6 for r in rows), 'nonzero wire output during fault'


@pytest.mark.parametrize('fault', ['command', 'lower', 'gate_exit', 'latch'])
def test_blocked_status_combined_fault(tmp_path, fault):
    h = BlockedChain(WORKSPACE, tmp_path, int(os.environ.get('SENTRY_COMBINED_DOMAIN_ID', '90')), 'first_trial')
    report = {'fault': fault}
    snapshots = []
    h.node.create_subscription(BridgeStatus, 'bridge_status',
        lambda msg: snapshots.append(dict(arrived=time.time(),
            stamp=msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9,
            online=msg.online, degraded=msg.degraded)), 100)
    try:
        gp = h.parameters('gate', ['health_timeout_s', 'recovery_hold_s'])
        bp = h.parameters('bridge', ['cmd_vel_timeout_s'])
        ap = h.parameters('adapter', ['cmd_vel_timeout_s'])
        report['parameters'] = dict(gate=gp, bridge=bp, adapter=ap)
        h.set_gate('startup_inhibit', False)
        h.baseline()
        (tmp_path / 'arm').touch()
        h.until(lambda: (tmp_path / 'entered').exists())
        begin = h.t()
        if fault == 'gate_exit':
            child = h.children.pop('gate')
            try:
                os.killpg(child.pid, signal.SIGINT)
                h.until(lambda: child.poll() is not None)
            finally:
                h.children['gate'] = child
                h.stop('gate')
        elif fault == 'latch':
            h.control['lower_flags'] = 1
        else:
            h.control[fault] = False
        budget = (bp['cmd_vel_timeout_s'] if fault == 'gate_exit' else
                  ap['cmd_vel_timeout_s'] if fault == 'command' else gp['health_timeout_s'])
        h.pump(gp['health_timeout_s'] + .8)
        blocked_end = h.t()
        stopped(h, begin + budget + .15, blocked_end)
        # Keep the fault present while the pre-fault healthy snapshot is delivered.
        (tmp_path / 'release').touch()
        h.until(lambda: (tmp_path / 'leaving').exists())
        h.pump(gp['recovery_hold_s'] + .6)
        stopped(h, begin + budget + .15, h.t())
        delayed = [s for s in snapshots if s['arrived'] - s['stamp'] > 1.5
                   and s['online'] and not s['degraded']]
        assert delayed, 'pre-fault healthy snapshot was not actually delivered late'
        report['delayed_healthy_snapshots'] = delayed
        fault_rows = [r for r in h.records['wire'] if begin <= r['t'] <= h.t()]
        last_motion = max((r['t'] for r in fault_rows if magnitude(r) > 1e-6), default=begin)
        report['wire_zero_delay_s'] = next(r['t'] for r in fault_rows
            if r['t'] > last_motion and magnitude(r) <= 1e-6) - begin
        assert not (tmp_path / 'expired').exists()
        if fault == 'latch':
            h.control['lower_flags'] = 0
            h.pump(.4)
            stopped(h, blocked_end, h.t())
            h.clear_bridge_latch()
        elif fault == 'gate_exit':
            h.spawn('gate')
            h.pump(.8)
            stopped(h, blocked_end, h.t())
            assert h.latest('gate_state')['flags'] & h.State.STARTUP_INHIBIT
            h.set_gate('startup_inhibit', False)
        else:
            h.control[fault] = True
        recovering = h.t()
        h.until(lambda: magnitude(h.latest('wire')) > .05)
        recovery_delay = h.t() - recovering
        if fault != 'gate_exit':
            assert h.t() - recovering >= gp['recovery_hold_s'] - .08
        h.baseline()
        rows = [r for r in h.records['wire'] if begin <= r['t'] <= blocked_end]
        times = [begin] + [r['t'] for r in rows] + [blocked_end]
        gap = max(b-a for a,b in zip(times,times[1:]))
        assert gap < .1, 'A1 watchdog exceeded during publication block'
        report.update(passed=True, blocked_max_a1_gap_s=gap,
                      recovery_delay_s=recovery_delay, blocked_start=begin, blocked_end=blocked_end)
    finally:
        (tmp_path / 'release').touch()
        cleanup = h.close()
        report.update(cleanup_errors=cleanup, processes=h.process_history)
        (tmp_path / 'result.json').write_text(json.dumps(report, indent=2))
        (tmp_path / 'timeline.json').write_text(json.dumps(h.records))
        assert not cleanup
        assert all(p.get('exit_code') == 0 for p in h.process_history)
