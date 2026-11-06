"""Faults in the verification tools must make their own evidence fail."""
import importlib.util
from pathlib import Path
import sys
from types import SimpleNamespace

import pytest

sys.path.insert(0, str(Path(__file__).parents[1]))
from sentry_simulation.command_rate import CommandRate
from sentry_simulation.stamp_matching import match_stamps, matching_failures
from sentry_simulation.timestamp_alignment import scan_fixed_baseline_time_shift


def load(name):
    spec = importlib.util.spec_from_file_location(name, Path(__file__).with_name(name + '.py'))
    module = importlib.util.module_from_spec(spec)
    sys.modules[name] = module
    spec.loader.exec_module(module)
    return module


@pytest.mark.parametrize('name,kind,args,hz', [
    ('verify_safety_gate', 'GateVerifier', ((.4, 0.),), 30),
    ('verify_motion_chain', 'MotionChainVerifier', (.4, 0.), 30),
    ('verify_gimbal_decoupling', 'GimbalVerifier', (0., (.4, 0.)), 30),
    ('verify_imu_consistency', 'ImuConsistencyVerifier', ('driver',), 100),
])
def test_ready_callbacks_do_not_change_command_rate(name, kind, args, hz):
    module = load(name)
    now, sent = [0.], []
    def publish(*_):
        sent.append(now[0])
    def spin(*_, **__):
        now[0] += .001
    module.time = SimpleNamespace(monotonic=lambda: now[0])
    module.rclpy = SimpleNamespace(spin_once=spin, ok=lambda: True)
    instance = SimpleNamespace(node=None, _node=None, cmd_pub=SimpleNamespace(publish=publish),
                               _publish=publish, _update_tf=lambda: None)
    args = (publish,) if args == ('driver',) else args
    # Repeated short phases must not each bypass the persistent send deadline.
    for _ in range(10):
        getattr(module, kind).spin_for(instance, .1, *args)
    assert .85 * hz <= len(sent) <= hz + 1
    assert min(b - a for a, b in zip(sent, sent[1:])) >= 1 / hz - 1e-9


def test_command_scheduler_skips_missed_deadlines_without_burst():
    rate = CommandRate(30.)
    assert rate.due(0.)
    assert rate.due(10.)
    assert not rate.due(10.)
    assert not rate.due(10.001)
    assert rate.due(10.034)


@pytest.mark.parametrize('fault', ['missing', 'reused', 'duplicate', 'backward', 'ambiguous',
                                  'one_period_shift', 'single_bad', 'mostly_bad', 'nan'])
def test_stamp_matching_rejects_unreliable_correspondences(fault):
    source = [1_000_000_000 + i * 100_000_000 for i in range(100)]
    output = list(source)
    if fault == 'missing': source.pop(40)
    if fault == 'reused': output.insert(1, output[0] + 1_000)
    if fault == 'duplicate': output[1] = output[0]
    if fault == 'backward': output[0], output[1] = output[1], output[0]
    if fault == 'ambiguous': output[1] += 50_000_000
    if fault == 'one_period_shift': output = [s + 100_000_000 for s in output]
    if fault == 'single_bad': output[40] += 20_000_000
    if fault == 'mostly_bad': output[8:] = [s + 20_000_000 for s in output[8:]]
    if fault == 'nan': output[40] = float('nan')
    stats, _ = match_stamps(output, source, .003)
    assert matching_failures(stats), stats


def test_early_upstream_samples_do_not_invalidate_complete_downstream_evidence():
    source = [i * 100_000_000 for i in range(100)]
    stats, _ = match_stamps([s + 1_000 for s in source[20:]], source, .003)
    assert not matching_failures(stats), stats
    assert stats['paired'] == 80


@pytest.mark.parametrize('bad_count', [0, 1, 92])
def test_checker_includes_bad_headers_even_with_valid_moving_trajectory(bad_count):
    module = load('verify_timestamp_alignment')
    stamps = [1_000_000_000 + i * 100_000_000 for i in range(100)]
    cloud = [{'stamp_ns': s, 'time_max_s': .000001} for s in stamps]
    lio = [{'stamp_ns': s + 1000 + (20_000_000 if i >= 100 - bad_count else 0)}
           for i, s in enumerate(stamps)]
    fake = SimpleNamespace(records={'cloud': cloud, 'lio_raw': lio})
    end = module.TimestampAlignmentVerifier._cloud_to_lio_end_stamp(fake)
    raw = module.TimestampAlignmentVerifier._nearest_stamp_delta(cloud, cloud, .001)
    odom = module.TimestampAlignmentVerifier._nearest_stamp_delta(lio, lio, .001)
    def x(s): return .4 * max(0., min(4., s * 1e-9 - 4.))
    gt = [(s, x(s), 0.) for s in range(0, 12_000_000_001, 20_000_000)]
    est = [(r['stamp_ns'], x(s), 0.) for r, s in zip(lio, stamps)]
    scan = scan_fixed_baseline_time_shift(gt, est, baseline_start_ns=3_000_000_000,
        baseline_end_ns=4_000_000_000, window_start_ns=4_000_000_000,
        window_end_ns=10_000_000_000, candidate_shifts_s=[i / 1000 for i in range(-250, 151, 5)])
    summary = {'ages': {'raw_cloud': {'p95_s': .001}}, 'adapter_stamp': raw,
               'cloud_to_lio': end, 'lio_to_odom_stamp': odom,
               'trajectory': {'lio_raw': scan, 'odom': scan}}
    failures = module._check(summary, SimpleNamespace(check=lambda: (True, 'valid GT')))
    assert bool(failures) == bool(bad_count), failures
    assert end['paired'] == 100
    assert end['over_limit'] == bad_count
