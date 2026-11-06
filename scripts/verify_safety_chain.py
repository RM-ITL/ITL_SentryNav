#!/usr/bin/env python3
"""Verify installed adapter→gate→bridge in localhost DDS and a generated PTY."""

import argparse
import hashlib
import json
import math
from pathlib import Path
import signal
import sys

from safety_chain_probe import Harness, SCENARIOS, magnitude, run_scenario


def safe_json(value):
    if isinstance(value, dict):
        return {key: safe_json(item) for key, item in value.items()}
    if isinstance(value, list):
        return [safe_json(item) for item in value]
    if isinstance(value, float) and not math.isfinite(value):
        return str(value)
    return value


def write(path, value):
    path.write_text(json.dumps(safe_json(value), ensure_ascii=False, indent=2, allow_nan=False) + '\n')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, required=True, help='New directory for parameters, timelines and logs')
    parser.add_argument('--domain', type=int, default=216, help='Dedicated localhost ROS domain (1..232)')
    parser.add_argument('--scenario', choices=SCENARIOS, action='append', help='Repeatable; default runs every scenario')
    parser.add_argument('--profile', choices=('diagnostic', 'first_trial'), default='diagnostic',
                        help='first_trial uses 0.2 s command timeouts and zero permitted spin')
    args = parser.parse_args()
    if not 1 <= args.domain <= 232:
        parser.error('--domain must be 1..232')
    workspace = Path(__file__).resolve().parents[1]
    output = args.output.expanduser().absolute()
    if output.exists() or output.is_symlink():
        parser.error('--output must not exist')
    output.mkdir(parents=True)
    report = {'schema_version': 1, 'passed': False, 'domain': args.domain, 'results': [],
              'boundary': 'Synthetic health/TF/terrain inputs and PTY wire peer. Installed software timing and '
                          'zero-output checks; no physical sensors, motor, vehicle stopping distance or obstacle acceptance.'}
    harness = None
    try:
        harness = Harness(workspace, output, args.domain, args.profile)
        report['namespace'] = harness.namespace
        report['profile'] = args.profile
        if harness.tuning is not None:
            report['tuning'] = harness.tuning.report()
        report['parameters'] = {role: harness.parameters(role, names) for role, names in {
            'gate': ['enabled', 'health_timeout_s', 'cmd_vel_timeout_s', 'recovery_hold_s', 'terrain_timeout_s',
                     'publish_rate_hz', 'max_planar_speed_mps', 'max_angular_speed_radps', 'startup_inhibit'],
            'adapter': ['cmd_vel_timeout_s', 'tf_timeout_s', 'spin_timeout_s', 'publish_rate_hz'],
            'bridge': ['cmd_vel_timeout_s', 'uplink_timeout_s', 'use_serial', 'mock_serial', 'device_name'],
        }.items()}
        report['installed_files'] = {}
        for role, child in harness.children.items():
            binary = Path(child.args[0])
            report['installed_files'][role] = {'path': str(binary), 'sha256': hashlib.sha256(binary.read_bytes()).hexdigest()}
        write(output / 'parameters.json', report['parameters'])
        harness.pump(.5)
        initial = [row for row in harness.records['wire'] if row['t'] >= harness.t() - .3]
        if len(initial) < 4 or any(magnitude(row) > 1e-6 for row in initial):
            raise RuntimeError('Startup inhibit did not keep PTY command output zero')
        report['startup_inhibit_zero'] = True
        for scenario in args.scenario or SCENARIOS:
            print('Checking ' + scenario, flush=True)
            result = run_scenario(harness, scenario, report['parameters'])
            report['results'].append(result)
            write(output / (scenario + '.json'), {'result': result, 'records': harness.records})
            write(output / 'result.json', report)
            if not result['passed']:
                raise RuntimeError(scenario + ': ' + '; '.join(result['errors']))
            print('PASS ' + scenario, flush=True)
        report['passed'] = True
    except (Exception, KeyboardInterrupt) as error:
        report['error'] = str(error)
        print('Safety-chain verification failed: ' + str(error), file=sys.stderr)
    finally:
        if harness is not None:
            cleanup_errors = harness.close()
            if cleanup_errors:
                report['passed'] = False
                report['cleanup_errors'] = cleanup_errors
            report['owned_children_remaining'] = list(harness.children)
            report['process_history'] = harness.process_history
            write(output / 'timeline.json', harness.records)
        write(output / 'result.json', report)
    return 0 if report['passed'] else 1


if __name__ == '__main__':
    def interrupted(signum, _frame):
        raise InterruptedError('Interrupted by signal ' + str(signum))
    signal.signal(signal.SIGTERM, interrupted)
    signal.signal(signal.SIGHUP, interrupted)
    raise SystemExit(main())
