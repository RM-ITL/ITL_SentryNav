"""No ROS graph: reject stale/foreign/physical identities while preserving PTY cleanup."""
import importlib.util
import json
import os
from pathlib import Path
import shlex
import subprocess
from types import SimpleNamespace

import pytest

REPO = Path(__file__).parents[3]
SPEC = importlib.util.spec_from_file_location('sim_bridge_identity', REPO / 'scripts/sim_bridge_identity.py')
IDENTITY = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(IDENTITY)


@pytest.fixture(scope='module')
def template():
    from sentry_bringup.entry import compile_entry
    return compile_entry(dict(entry='production_sim', robot_radius=.42))


@pytest.fixture
def make_identity(tmp_path, template):
    def make(*, device='/dev/pts/123', entry='production_sim', extra_arguments=None, remappings=None):
        from sentry_config.plan import RunPlan, materialize, strict_json
        from sentry_config.resources import bind_resource
        root = tmp_path / 'sessions'
        session = root / 'sim_owned'
        session.mkdir(parents=True)
        bound = bind_resource(template, 'pty', path='/dev/pts/123', producer='sim_production_fixture',
                              evidence={'pid': 12345, 'test': True})
        data = bound.document
        data['resources']['pty']['path'] = device
        data['request']['entry'] = entry
        if extra_arguments is not None:
            data['processes']['bridge']['arguments'] = extra_arguments
        if remappings is not None:
            data['processes']['bridge']['remappings'] = remappings
        bound = RunPlan(data)
        bundle = materialize(bound, session / 'pty_bound')
        marker = strict_json((bundle / 'COMPLETE.json').read_bytes())
        pid, ticks = 12345, '67890'
        proc_root = tmp_path / 'proc'
        proc = proc_root / str(pid)
        proc.mkdir(parents=True)
        fields = ['S'] + ['0'] * 19
        fields[19] = ticks
        (proc / 'stat').write_text(f'{pid} (bridge (worker)) ' + ' '.join(fields))
        boot = proc_root / 'sys/kernel/random/boot_id'
        boot.parent.mkdir(parents=True)
        boot.write_text('test-boot\n')
        env = dict(ITL_SENTRYNAV_SESSION_DIR=str(session), ROS_DOMAIN_ID='225')
        (proc / 'environ').write_bytes(b'\0'.join((k + '=' + v).encode() for k, v in env.items()) + b'\0')
        process = data['processes']['bridge']
        argv = [str(REPO / 'install/sentry_bridge/lib/sentry_bridge/sentry_bridge_node'),
                *process['arguments'], '--ros-args', '-r', '__node:=sentry_bridge', '--params-file',
                str(bundle / 'parameters/bridge.yaml')]
        for source, target in process['remappings']:
            argv.extend(['-r', source + ':=' + target])
        (proc / 'cmdline').write_bytes(b'\0'.join(a.encode() for a in argv) + b'\0')
        receipt_path = session / 'bridge_attempt/receipt.json'
        receipt_path.parent.mkdir()
        receipt = dict(schema_version=1, stage='bridge', run_id='test-run', bundle_root=str(bundle),
                       semantic_sha256=bound.semantic_sha256, bundle_sha256=marker['bundle_sha256'],
                       host=dict(boot_id='test-boot', domain='225', rmw='rmw_fastrtps_cpp'),
                       processes={'bridge': dict(pid=pid, start_ticks=ticks,
                                                nodes=['/sentry_bridge'], exited=False)})
        receipt_path.write_text(json.dumps(receipt))
        return SimpleNamespace(root=root, session=session, proc_root=proc_root, proc=proc, argv=argv,
                               receipt=receipt, receipt_path=receipt_path, bundle=bundle, pid=pid, ticks=ticks)
    return make


def classify(case, scope=None):
    return IDENTITY.classify(case.pid, REPO, case.root, scope, proc_root=case.proc_root)


def set_argv(case, argv):
    (case.proc / 'cmdline').write_bytes(b'\0'.join(a.encode() for a in argv) + b'\0')


def test_planned_bridge_is_owned_even_when_pty_is_closed_and_launcher_is_gone(make_identity):
    case = make_identity()
    assert classify(case)[0] == 0
    assert classify(case, case.session)[0] == 0
    # No fake /proc/fd or launcher entry exists; cleanup must work during reconnect.


@pytest.mark.parametrize('fault', [
    'pid', 'start_ticks', 'exited', 'node', 'stage', 'bundle_root', 'bundle_sha256',
    'semantic_sha256', 'boot', 'domain', 'rmw', 'missing', 'symlink',
])
def test_stale_or_incomplete_receipt_is_unverified_not_unrelated(make_identity, fault):
    case = make_identity()
    row = case.receipt['processes']['bridge']
    if fault == 'pid':
        row['pid'] += 1
    elif fault == 'start_ticks':
        row['start_ticks'] = 'old'
    elif fault == 'exited':
        row['exited'] = True
    elif fault == 'node':
        row['nodes'] = ['/other_bridge']
    elif fault == 'stage':
        case.receipt['stage'] = 'initial'
    elif fault in ('bundle_root', 'bundle_sha256', 'semantic_sha256'):
        case.receipt[fault] = 'wrong'
    elif fault in ('boot', 'domain', 'rmw'):
        case.receipt['host']['boot_id' if fault == 'boot' else fault] = 'wrong'
    elif fault == 'missing':
        case.receipt_path.unlink()
    elif fault == 'symlink':
        target = case.receipt_path.with_name('old.json')
        case.receipt_path.rename(target)
        case.receipt_path.symlink_to(target)
    if fault not in ('missing', 'symlink'):
        case.receipt_path.write_text(json.dumps(case.receipt))
    assert classify(case)[0] == 2


@pytest.mark.parametrize('fault', ['override', 'other_params', 'yaml_drift', 'manifest_drift', 'missing_bundle'])
def test_plan_or_arguments_cannot_hide_a_different_serial_owner(make_identity, fault):
    case = make_identity()
    if fault == 'override':
        set_argv(case, case.argv + ['-p', 'device_name:=/dev/gimbal'])
    elif fault == 'other_params':
        argv = list(case.argv)
        argv[argv.index('--params-file') + 1] = '/elsewhere/bridge.yaml'
        set_argv(case, argv)
    elif fault == 'yaml_drift':
        with (case.bundle / 'parameters/bridge.yaml').open('a') as stream:
            stream.write('# changed after launch\n')
    elif fault == 'manifest_drift':
        marker = case.bundle / 'COMPLETE.json'
        data = json.loads(marker.read_text())
        data['bundle_sha256'] = '0' * 64
        marker.write_text(json.dumps(data))
    elif fault == 'missing_bundle':
        (case.bundle / 'COMPLETE.json').unlink()
    assert classify(case)[0] == 2


@pytest.mark.parametrize('device', ['/dev/gimbal', '/dev/ttyUSB0', '/dev/pts/not-a-number'])
def test_non_pty_resource_is_never_a_simulation_cleanup_target(make_identity, device):
    assert classify(make_identity(device=device))[0] == 2


def test_non_simulation_entry_is_not_authorized_by_a_copied_receipt(make_identity):
    assert classify(make_identity(entry='first_trial/navigation'))[0] == 2


@pytest.mark.parametrize('fault', ['no_marker', 'other_scope', 'foreign_binary', 'zombie', 'exited'])
def test_unrelated_or_exited_process_is_not_a_cleanup_target(make_identity, fault):
    case = make_identity()
    scope = None
    if fault == 'no_marker':
        (case.proc / 'environ').write_bytes(b'ROS_DOMAIN_ID=225\0')
    elif fault == 'other_scope':
        scope = case.root / 'sim_other'
    elif fault == 'foreign_binary':
        set_argv(case, ['/another/workspace/sentry_bridge_node', *case.argv[1:]])
    elif fault == 'zombie':
        path = case.proc / 'stat'
        path.write_text(path.read_text().replace(') S ', ') Z '))
    elif fault == 'exited':
        (case.proc / 'stat').unlink()
    assert classify(case, scope)[0] == 1


@pytest.mark.parametrize('extra,expected', [
    ([], 0),
    (['-p', 'device_name:=/dev/gimbal'], 2),
    (['-p', 'sentry_bridge:device_name:=/dev/gimbal'], 2),
    (['--params-file', '/some/unknown.yaml'], 2),
    (['-p', 'mock_serial:=true'], 2),
])
def test_legacy_inline_pty_remains_supported_without_ambiguous_overrides(make_identity, extra, expected):
    case = make_identity()
    set_argv(case, [case.argv[0], '--ros-args', '-p', 'use_sim_time:=true', '-p', 'use_serial:=true',
                   '-p', 'mock_serial:=false', '-p', 'device_name:=/dev/pts/123', *extra])
    assert classify(case)[0] == expected


@pytest.mark.parametrize('malformed', [[], None, {'schema_version': True}])
def test_malformed_receipt_is_unverified(make_identity, malformed):
    case = make_identity()
    case.receipt_path.write_text(json.dumps(malformed))
    assert classify(case)[0] == 2


def test_malformed_host_is_unverified(make_identity):
    case = make_identity()
    case.receipt['host'] = []
    case.receipt_path.write_text(json.dumps(case.receipt))
    assert classify(case)[0] == 2


@pytest.mark.parametrize('options', [
    {'extra_arguments': ['--ros-args', '-p', 'device_name:=/dev/gimbal']},
    {'remappings': [['cmd_vel', '/cmd_vel'], ['__node', 'another_bridge']]},
])
def test_custom_plan_cannot_authorize_raw_arguments_or_other_wiring(make_identity, options):
    assert classify(make_identity(**options))[0] == 2


def test_pid_reuse_during_verification_is_not_a_match(make_identity, monkeypatch):
    case = make_identity()
    original = IDENTITY._planned_pty
    def restarted(*args):
        original(*args)
        path = case.proc / 'stat'
        path.write_text(path.read_text().replace(case.ticks, '999999'))
    monkeypatch.setattr(IDENTITY, '_planned_pty', restarted)
    assert classify(case)[0] == 1


def test_unverified_bridge_blocks_empty_session_verdict_without_signaling():
    body = f'''
source {shlex.quote(str(REPO / 'scripts/clean_sim_runtime.sh'))}
SIM_SESSION_SCOPED=true
sim_pid_matches() {{ [[ "$1" == "$$" ]] && return 2; return 1; }}
# No real process is a signal target in this test.
ps() {{ printf '%s simulated_bridge\\n' "$$"; }}
print_matching_processes() {{ printf 'unverified pid=%s\\n' "$@"; }}
node_list() {{ return 97; }}
check_sim_clean
'''
    result = subprocess.run(['bash', '-c', body], cwd=REPO, text=True,
                            capture_output=True, timeout=10)
    assert result.returncode != 0
    assert '不能确认零残留' in result.stderr
    assert 'PASS' not in result.stdout
