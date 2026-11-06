"""Real local leases/proc/rsync; SSH and ROS hardware are never used."""
import importlib.util
import json
import os
from pathlib import Path
import shlex
import subprocess
import sys
import time

import pytest

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / 'scripts'))
import workspace_guard as guard


@pytest.fixture
def workspace(tmp_path):
    path = tmp_path / "workspace ' with spaces $literal"
    path.mkdir()
    return path


def test_runtime_leases_exclude_maintenance_and_reverse(workspace):
    with guard.WorkspaceLease(workspace):
        with guard.WorkspaceLease(workspace):
            with pytest.raises(RuntimeError, match='并发'):
                with guard.WorkspaceLease(workspace, maintenance=True):
                    pytest.fail('maintenance entered')
    with guard.WorkspaceLease(workspace, maintenance=True):
        with pytest.raises(RuntimeError, match='并发'):
            with guard.WorkspaceLease(workspace):
                pytest.fail('runtime entered')
        with pytest.raises(RuntimeError, match='并发'):
            with guard.WorkspaceLease(workspace, maintenance=True):
                pytest.fail('second maintainer entered')
    with guard.WorkspaceLease(workspace):
        pass


def test_aliases_share_one_lease(workspace, tmp_path):
    alias = tmp_path / 'alias'
    alias.symlink_to(workspace, target_is_directory=True)
    with guard.WorkspaceLease(alias):
        with pytest.raises(RuntimeError, match='并发'):
            with guard.WorkspaceLease(workspace, maintenance=True):
                pytest.fail('alias escaped lease')


def test_inherited_lease_outlives_parent_close(workspace):
    child = None
    try:
        with guard.WorkspaceLease(workspace) as lease:
            child = subprocess.Popen([sys.executable, '-c', 'import time; time.sleep(30)'],
                                     pass_fds=(lease.fd,))
        assert child.poll() is None
        with pytest.raises(RuntimeError, match='并发'):
            with guard.WorkspaceLease(workspace, maintenance=True):
                pytest.fail('inherited lease was released')
    finally:
        if child is not None:
            child.terminate()
            child.wait(timeout=5)
    with guard.WorkspaceLease(workspace, maintenance=True):
        pass


@pytest.mark.parametrize('operation,code', [('sync', 0), ('build', 7), ('partial-build', 0)])
def test_incomplete_operations_keep_runtime_blocked(workspace, operation, code):
    result = guard.maintain(workspace, operation, [sys.executable, '-c', f'raise SystemExit({code})'])
    assert result == code
    pending = workspace / 'outputs' / guard.PENDING_NAME
    assert json.loads(pending.read_text())['operation'] == operation
    with pytest.raises(RuntimeError, match='维护未完成'):
        with guard.WorkspaceLease(workspace):
            pytest.fail('incomplete workspace started')
    assert guard.maintain(workspace, 'build', [sys.executable, '-c', 'pass']) == 0
    assert not pending.exists()
    with guard.WorkspaceLease(workspace):
        pass


def test_busy_rejection_cannot_run_command_or_create_pending(workspace):
    target = workspace / 'command_ran'
    with guard.WorkspaceLease(workspace):
        with pytest.raises(RuntimeError, match='并发'):
            guard.maintain(workspace, 'build', [sys.executable, '-c',
                'from pathlib import Path; Path(__import__("sys").argv[1]).touch()', str(target)])
    assert not target.exists()
    assert not (workspace / 'outputs' / guard.PENDING_NAME).exists()


@pytest.mark.parametrize('part', ['outputs', 'lock', 'pending'])
def test_symlink_state_is_not_followed(workspace, tmp_path, part):
    protected = tmp_path / 'protected'
    protected.write_text('untouched')
    if part == 'outputs':
        (workspace / 'outputs').symlink_to(tmp_path, target_is_directory=True)
    else:
        (workspace / 'outputs').mkdir()
        name = guard.LOCK_NAME if part == 'lock' else guard.PENDING_NAME
        (workspace / 'outputs' / name).symlink_to(protected)
    with pytest.raises((OSError, RuntimeError)):
        guard.maintain(workspace, 'build', [sys.executable, '-c', 'pass'])
    assert protected.read_text() == 'untouched'


def test_malformed_marker_is_not_assumed_complete(workspace):
    (workspace / 'outputs').mkdir()
    (workspace / 'outputs' / guard.PENDING_NAME).write_text('{broken')
    with pytest.raises(RuntimeError, match='维护未完成'):
        with guard.WorkspaceLease(workspace):
            pytest.fail('malformed marker was ignored')


def test_process_bindings_are_workspace_scoped(workspace, tmp_path):
    other = tmp_path / (workspace.name + '-other')
    checks = [
        (str(workspace / 'install/pkg/lib/node'), ['node'], '/', {}, True),
        (str(workspace / 'install/pkg/lib/node') + ' (deleted)', ['node'], '/', {}, True),
        ('/usr/bin/python3', ['python3', str(workspace / 'install/pkg/lib/node.py')], '/', {}, True),
        ('/usr/bin/python3', ['python3', 'scripts/new_sentry_trial.py'], str(workspace), {}, True),
        ('/opt/ros/humble/lib/controller', ['controller', '--ros-args', '--params-file', str(workspace / 'outputs/bundle/gate.yaml')], '/', {}, True),
        ('/usr/bin/python3', ['python3', '/opt/ros/humble/bin/ros2', 'launch', 'sentry_bringup', 'competition.launch.py'], '/', {'AMENT_PREFIX_PATH': str(workspace / 'install/pkg')}, True),
        ('/usr/bin/make', ['make'], str(workspace / 'build/pkg'), {}, True),
        (str(other / 'install/pkg/lib/node'), ['node'], '/', {}, False),
        ('/usr/bin/bash', ['bash', '-c', 'echo ' + str(workspace)], '/', {}, False),
        ('/usr/bin/bash', ['bash'], str(workspace), {}, False),
        ('/usr/bin/python3', ['python3', '/opt/ros/humble/bin/ros2', 'daemon', 'start'], '/', {'AMENT_PREFIX_PATH': str(workspace / 'install/pkg')}, False),
    ]
    for executable, argv, cwd, environment, expected in checks:
        assert bool(guard.process_reason(workspace, executable, argv, cwd, environment)) is expected


def test_legacy_process_blocks_without_being_signalled(workspace):
    # No ROS: the owned sleeper has the same fixed-parameter binding as a legacy node.
    child = subprocess.Popen([sys.executable, '-c', 'import time; time.sleep(30)',
                              '--ros-args', '--params-file', str(workspace / 'outputs/old.yaml')])
    try:
        end = time.monotonic() + 3
        while time.monotonic() < end:
            found = guard.active_processes(workspace)
            if any(row['pid'] == child.pid for row in found):
                break
            time.sleep(.01)
        assert any(row['pid'] == child.pid for row in found)
        with pytest.raises(RuntimeError, match='仍有进程'):
            guard.maintain(workspace, 'sync', ['/bin/true'])
        assert child.poll() is None  # The guard never kills it.
        assert not (workspace / 'outputs' / guard.PENDING_NAME).exists()
    finally:
        child.terminate()
        child.wait(timeout=5)


def test_unavailable_proc_is_not_idle(workspace, tmp_path):
    with pytest.raises(RuntimeError, match='/proc is unavailable'):
        guard.active_processes(workspace, tmp_path / 'no_proc')


def test_bad_proc_record_is_not_idle(workspace, tmp_path):
    proc = tmp_path / 'proc'
    own = proc / str(os.getpid())
    own.mkdir(parents=True)
    own.joinpath('stat').write_text(f'{os.getpid()} (self) S 0 ' + '0 ' * 18)
    bad = proc / '99999999'
    bad.mkdir()
    bad.joinpath('stat').write_text('broken')
    with pytest.raises(RuntimeError, match='Cannot inspect'):
        guard.active_processes(workspace, proc)


@pytest.mark.parametrize('argv,refused', [
    (['(protected-session-helper)'], False),
    (['/usr/bin/python3', '-m', 'sentry_node'], True),
    (['/opt/ros/humble/lib/nav2_controller/controller_server', '--ros-args'], True),
])
def test_permission_scope_keeps_potential_runtime_fail_closed(workspace, tmp_path, monkeypatch, argv, refused):
    proc = tmp_path / 'proc'
    own = proc / str(os.getpid())
    own.mkdir(parents=True)
    own.joinpath('stat').write_text(f'{os.getpid()} (self) S 0 ' + '0 ' * 18)
    item = proc / '99999999'
    item.mkdir()
    item.joinpath('stat').write_text('99999999 (candidate) S 0 ' + '0 ' * 18)
    item.joinpath('cmdline').write_bytes(('\0'.join(argv) + '\0').encode())
    readlink = os.readlink
    def denied(path, *args, **kwargs):
        if Path(path) == item / 'exe':
            raise PermissionError('protected executable')
        return readlink(path, *args, **kwargs)
    monkeypatch.setattr(os, 'readlink', denied)
    if refused:
        with pytest.raises(RuntimeError, match='Cannot inspect'):
            guard.active_processes(workspace, proc)
    else:
        assert guard.active_processes(workspace, proc) == []


def prefix(workspace, operation):
    source = ('source ./nav.sh >/dev/null\nNUC_WS=' + shlex.quote(str(workspace)) +
              '\nmaintenance_prefix ' + shlex.quote(operation))
    result = subprocess.run(['bash', '-c', source], cwd=ROOT, text=True, capture_output=True, timeout=5)
    assert result.returncode == 0, result.stderr
    return result.stdout


def test_bootstrap_executes_without_remote_project_modules(workspace):
    assert not (workspace / 'scripts').exists()
    command = prefix(workspace, 'sync') + " /bin/sh -c 'printf protocol_payload'"
    result = subprocess.run(['bash', '-c', command], text=True, capture_output=True, timeout=10)
    assert result.returncode == 0, result.stderr
    assert result.stdout == 'protocol_payload'  # No guard stdout contaminates rsync.
    assert (workspace / 'outputs' / guard.PENDING_NAME).is_file()


@pytest.mark.parametrize('busy', [False, True])
def test_real_rsync_receiver_is_guarded_without_any_ssh(workspace, tmp_path, busy):
    source = tmp_path / 'source'
    source.mkdir()
    (source / 'new.txt').write_text('new')
    (workspace / 'old.txt').write_text('old')
    # Implements the local ssh argv convention but can only run a local shell.
    transport = tmp_path / 'local_transport'
    transport.write_text('#!/bin/bash\nshift\nexec /bin/bash -c "$*"\n')
    transport.chmod(0o755)
    command = ['rsync', '-a', '--protect-args', '--delete', '--exclude=/outputs/',
               '-e', str(transport), '--rsync-path=' + prefix(workspace, 'sync') + ' rsync',
               str(source) + '/', 'unused-host:' + str(workspace) + '/']
    lease = guard.WorkspaceLease(workspace) if busy else None
    try:
        if lease:
            lease.__enter__()
        result = subprocess.run(command, text=True, capture_output=True, timeout=15)
    finally:
        if lease:
            lease.close()
    if busy:
        assert result.returncode != 0
        assert (workspace / 'old.txt').read_text() == 'old'
        assert not (workspace / 'new.txt').exists()
    else:
        assert result.returncode == 0, result.stderr
        assert not (workspace / 'old.txt').exists()
        assert (workspace / 'new.txt').read_text() == 'new'
        assert (workspace / 'outputs' / guard.PENDING_NAME).is_file()


def test_build_requires_guard_and_only_full_build_checks_and_finishes(workspace):
    command = ('source ./nav.sh >/dev/null\nNUC_WS=' + shlex.quote(str(workspace)) +
               '\nbuild_remote_command preview\nNAV_BUILD_SELECTION=(--packages-select point_lio)\n'
               'build_remote_command preview')
    result = subprocess.run(['bash', '-c', command], cwd=ROOT, text=True, capture_output=True, timeout=5)
    assert result.returncode == 0, result.stderr
    assert '模式: build' in result.stdout and '模式: partial-build' in result.stdout
    assert result.stdout.count('config_contracts.py --check --installed') == 1
    assert 'base64' not in result.stdout  # Human preview, not a 20 KB bootstrap blob.


def test_missing_local_helper_cannot_fall_back_to_unguarded_remote_build(workspace):
    command = ('source ./nav.sh >/dev/null\nNAV_SCRIPT_DIR=' + shlex.quote(str(workspace)) +
               '\nremote_shell() { echo UNGUARDED_REMOTE; }\ncmd_build')
    result = subprocess.run(['bash', '-c', command], cwd=ROOT, text=True, capture_output=True, timeout=5)
    assert result.returncode != 0
    assert 'UNGUARDED_REMOTE' not in result.stdout
    assert '尚未连接远端' in result.stdout + result.stderr


def trial_module():
    spec = importlib.util.spec_from_file_location('guard_trial', ROOT / 'scripts/new_sentry_trial.py')
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def test_first_trial_refuses_pending_before_plan_compilation(workspace, monkeypatch):
    trial = trial_module()
    (workspace / 'outputs').mkdir()
    (workspace / 'outputs' / guard.PENDING_NAME).write_text('{}')
    monkeypatch.setattr(trial, 'REPO', workspace)
    monkeypatch.setattr(trial, 'make_plan', lambda *args, **kw: {})
    monkeypatch.setattr(trial, 'execute_plan', lambda *args, **kw: pytest.fail('plan executed'))
    monkeypatch.setattr(sys, 'argv', ['trial', 'mapping', '--world', 'trial_guard', '--robot-radius', '.42'])
    assert trial.main() == 1
    assert not (workspace / 'outputs/first_trials').exists()


def test_first_trial_holds_lease_through_execution(workspace, monkeypatch):
    trial = trial_module()
    monkeypatch.setattr(trial, 'REPO', workspace)
    monkeypatch.setattr(trial, 'make_plan', lambda *args, **kw: {})
    def execute(args, plan, fd):
        assert os.fstat(fd)
        with pytest.raises(RuntimeError, match='并发'):
            with guard.WorkspaceLease(workspace, maintenance=True):
                pytest.fail('maintenance overlapped first-trial')
        return 37
    monkeypatch.setattr(trial, 'execute_plan', execute)
    monkeypatch.setattr(sys, 'argv', ['trial', 'mapping', '--world', 'trial_guard', '--robot-radius', '.42'])
    assert trial.main() == 37
    with guard.WorkspaceLease(workspace, maintenance=True):
        pass
