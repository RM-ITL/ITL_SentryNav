#!/usr/bin/env python3
"""Classify a simulation bridge for cleanup without opening a device or querying ROS.

0: verified owned PTY bridge; 1: unrelated/exited; 2: session member whose identity
cannot be verified. The cleaner must not signal 2 or report that session as empty.
"""
import argparse
import os
from pathlib import Path
import re
import sys


class IdentityError(ValueError):
    pass


def _require(condition, message):
    if not condition:
        raise IdentityError(message)


def _start_ticks(proc):
    # comm may contain spaces and parentheses.
    fields = (proc / 'stat').read_text().rsplit(')', 1)[1].split()
    return None if fields[0] == 'Z' else fields[19]


def _legacy_pty(argv):
    _require(argv[1:2] == ['--ros-args'], 'Unrecognized legacy bridge arguments')
    parameters = {}
    index = 2
    while index < len(argv):
        option = argv[index]
        _require(index + 1 < len(argv) and option in ('-p', '--param', '-r', '--remap'),
                 'Unexpected bridge option/parameter file')
        value = argv[index + 1]
        if option in ('-p', '--param'):
            name, separator, value = value.partition(':=')
            _require(separator and name not in parameters and ':' not in name,
                     'Duplicate or node-qualified bridge override')
            parameters[name] = value
        index += 2
    _require(re.fullmatch(r'/dev/pts/[0-9]+', parameters.get('device_name', '')),
             'Bridge device is not an explicit PTY')
    _require(parameters.get('use_sim_time') == 'true'
             and parameters.get('use_serial') == 'true'
             and parameters.get('mock_serial') == 'false', 'Not a real-serial simulation bridge')


def _planned_pty(pid, ticks, argv, environment, session, proc_root):
    # Reuse the bundle contract, including generated YAML/hash verification. Do not
    # invent a permissive YAML reader or require current source/install equivalence
    # during emergency cleanup of an older, still-owned attempt.
    from sentry_config.plan import load_bundle, receipt_roles, stable_read, strict_json

    bundle = session / 'pty_bound'
    receipt_path = session / 'bridge_attempt/receipt.json'
    _require(not bundle.is_symlink() and not receipt_path.is_symlink()
             and not receipt_path.parent.is_symlink(), 'Symlinked bridge identity')
    receipt = strict_json(stable_read(receipt_path))
    _require(type(receipt) is dict and type(receipt.get('schema_version')) is int
             and receipt['schema_version'] == 1 and receipt.get('stage') == 'bridge'
             and type(receipt.get('run_id')) is str and bool(receipt['run_id']),
             'Not a bridge-stage receipt')
    _require(receipt.get('bundle_root') == str(bundle), 'Receipt belongs to another bundle')
    plan = load_bundle(bundle)
    data = plan.document
    marker = strict_json(stable_read(bundle / 'COMPLETE.json'))
    _require(data.get('request', {}).get('entry') == 'production_sim', 'Not a production simulation plan')
    _require(receipt.get('semantic_sha256') == plan.semantic_sha256
             and receipt.get('bundle_sha256') == marker['bundle_sha256'], 'Receipt/bundle identity mismatch')
    _require(receipt_roles(plan, receipt) == {'bridge'}, 'Receipt does not own exactly the bridge')
    row = receipt['processes']['bridge']
    _require(row['pid'] == pid and row['start_ticks'] == ticks, 'Stale bridge PID/start time')
    host = receipt.get('host', {})
    _require(type(host) is dict, 'Malformed receipt host identity')
    _require(host.get('boot_id') == (proc_root / 'sys/kernel/random/boot_id').read_text().strip()
             and host.get('domain') == environment.get('ROS_DOMAIN_ID', '0')
             and host.get('rmw') == environment.get('RMW_IMPLEMENTATION', 'rmw_fastrtps_cpp'),
             'Receipt belongs to another boot/domain/RMW')
    process = data['processes']['bridge']
    _require(set(process['nodes']) == {'/sentry_bridge'} and process['arguments'] == []
             and process['remappings'] == [['cmd_vel', '/cmd_vel_safe_sim'],
                                          ['serial/gimbal_joint_state', '/sim/unused_gimbal_feedback']],
             'Unregistered bridge nodes/arguments/remappings')
    params = process['nodes']['/sentry_bridge']
    resource = data['resources']['pty']
    _require(resource['kind'] == 'device' and resource['producer'] == 'sim_production_fixture'
             and re.fullmatch(r'/dev/pts/[0-9]+', resource['path'])
             and params['device_name'] == 'resource://pty', 'Plan is not bound to a fixture PTY')
    _require(process['package'] == 'sentry_bridge' and process['executable'] == 'sentry_bridge_node'
             and params['use_sim_time'] is True and params['use_serial'] is True
             and params['mock_serial'] is False, 'Wrong bridge process/mode')
    expected = [argv[0], *process['arguments'], '--ros-args', '-r', '__node:=sentry_bridge',
                '--params-file', str(bundle / 'parameters/bridge.yaml')]
    for source, target in process['remappings']:
        expected.extend(['-r', source + ':=' + target])
    _require(argv == expected, 'Bridge argv differs from the owned plan (extra overrides are refused)')


def classify(pid, workspace, sessions_root, scope=None, *, proc_root=Path('/proc')):
    """Return (exit code, reason); proc_root is injectable for non-ROS counterexamples."""
    workspace, root, proc_root = Path(workspace).resolve(), Path(sessions_root).resolve(), Path(proc_root)
    proc = proc_root / str(pid)
    try:
        ticks = _start_ticks(proc)
        argv = [os.fsdecode(x) for x in (proc / 'cmdline').read_bytes().split(b'\0') if x]
        env_rows = [os.fsdecode(x) for x in (proc / 'environ').read_bytes().split(b'\0') if x]
        environment = dict(row.split('=', 1) for row in env_rows)
        raw_session = environment.get('ITL_SENTRYNAV_SESSION_DIR', '')
        session = Path(raw_session)
        if (ticks is None or not argv or not session.is_absolute()
                or not re.fullmatch(r'sim_[A-Za-z0-9_-]+', session.name)
                or session.parent != root or session.is_symlink()
                or session != session.resolve() or scope and session != Path(scope).resolve()):
            return 1, 'Not a live member of the selected simulation session'
        binary = workspace / 'install/sentry_bridge/lib/sentry_bridge/sentry_bridge_node'
        if Path(argv[0]).resolve() != binary.resolve():
            return 1, 'Not this workspace bridge executable'
    except (OSError, ValueError, IndexError):
        return 1, 'Process exited or has no matching session identity'
    try:
        if '--params-file' in argv:
            _planned_pty(pid, ticks, argv, environment, session, proc_root)
        else:
            _legacy_pty(argv)
        if _start_ticks(proc) != ticks:
            return 1, 'Process exited/restarted during verification'
        return 0, 'Verified owned PTY bridge'
    except (OSError, ValueError, KeyError, TypeError, IndexError, ImportError) as error:
        return 2, str(error)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('pid', type=int)
    parser.add_argument('workspace', type=Path)
    parser.add_argument('sessions_root', type=Path)
    parser.add_argument('--scope', type=Path)
    args = parser.parse_args()
    status, reason = classify(args.pid, args.workspace, args.sessions_root, args.scope)
    if status == 2:
        print(f'WARN: session bridge PID {args.pid} identity unverified; not signaling: {reason}', file=sys.stderr)
    return status


if __name__ == '__main__':
    raise SystemExit(main())
