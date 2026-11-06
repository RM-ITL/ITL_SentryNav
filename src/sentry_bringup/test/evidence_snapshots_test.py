"""Late-starting nodes, failed CLI dumps and cancellation retain honest evidence."""
import importlib.util
import errno
import json
import os
from pathlib import Path
import sys
import time

import pytest
import yaml

sys.path.insert(0, str(Path(__file__).parents[3]/'scripts'))
from evidence_snapshots import SnapshotTasks, save_runtime_identity
import evidence_snapshots as snapshots


@pytest.fixture(autouse=True)
def isolated_query_domain(monkeypatch):
    monkeypatch.setenv('ROS_DOMAIN_ID','228')


def poll_until(tasks, condition, seconds=8):
    deadline = time.monotonic() + seconds
    while not condition():
        assert time.monotonic() < deadline, tasks.results
        tasks.poll()
        time.sleep(.01)


@pytest.fixture
def lifecycle_cli(tmp_path, monkeypatch):
    binary = tmp_path/'bin'
    binary.mkdir()
    script = binary/'ros2'
    script.write_text('''#!/usr/bin/env python3
import os,sys
from pathlib import Path
state = Path(os.environ['SNAPSHOT_STATE'])
phase = state.read_text()
if sys.argv[1:3] == ['lifecycle','get']:
    if phase == 'missing':
        print('Node not found'); sys.exit(1)
    print({'early':'unconfigured [1]', 'transition':'configuring [10]',
           'ready':'inactive [2]', 'active':'active [3]',
           'cleanup_during_dump':'active [3]', 'during_dump':'unconfigured [1]'}[phase])
elif sys.argv[1:3] == ['param','dump']:
    print(sys.argv[-1]+':\\n  ros__parameters:\\n    use_sim_time: false')
    if phase in ('ready', 'active', 'cleanup_during_dump'):
        print('    FollowPath:\\n      ObstaclesCritic:\\n        cost_scaling_factor: 10.0')
    if phase == 'during_dump':
        state.write_text('ready')
    if phase == 'cleanup_during_dump':
        state.write_text('early')
else:
    print('/controller_server')
''')
    script.chmod(0o755)
    state = tmp_path/'state'
    state.write_text('early')
    monkeypatch.setenv('SNAPSHOT_STATE', str(state))
    monkeypatch.setenv('PATH', str(binary)+os.pathsep+os.environ['PATH'])
    monkeypatch.setattr(snapshots, 'BASE_NODES', ('controller_server',))
    monkeypatch.setitem(snapshots.MODE_NODES, 'navigation', ())
    return state


@pytest.mark.parametrize('phase', ['early', 'transition', 'missing', 'during_dump', 'cleanup_during_dump'])
@pytest.mark.parametrize('ready_state', ['ready', 'active'])
def test_lifecycle_dump_waits_for_configuration(tmp_path, monkeypatch, lifecycle_cli, phase, ready_state):
    lifecycle_cli.write_text(phase)
    tasks = SnapshotTasks(tmp_path, 1, mode='navigation', retry_interval=.05)
    name = 'params_controller_server'
    try:
        poll_until(tasks, lambda: tasks.results.get(name, {}).get('有效'))
        first = dict(tasks.results[name])
        assert not first.get('完成', first['有效'])
        assert not first['配置后快照']
        early_path = tmp_path/first['attempt_file']
        early = early_path.read_bytes()
        assert (b'cost_scaling_factor' in early) == (phase == 'cleanup_during_dump')
        lifecycle_cli.write_text(ready_state)
        poll_until(tasks, lambda: tasks.results.get(name, {}).get('完成'))
        result = tasks.results[name]
        assert result['配置后快照'] and result['尝试次数'] >= 2
        params = yaml.safe_load((tmp_path/(name+'.yaml')).read_text())
        assert params['/controller_server']['ros__parameters']['FollowPath']['ObstaclesCritic']['cost_scaling_factor'] == 10.0
        assert early_path.read_bytes() == early
        successful = result['尝试次数']
        lifecycle_cli.write_text('early')
        for _ in range(10):
            tasks.poll(); time.sleep(.01)
        assert tasks.results[name]['尝试次数'] == successful
    finally:
        tasks.poll(close=True)
    assert not tasks.tasks


def test_lifecycle_worker_timeout_and_close_reap_query_children(tmp_path, monkeypatch):
    binary = tmp_path/'bin'
    binary.mkdir()
    script = binary/'ros2'
    script.write_text('''#!/usr/bin/env python3
import os,sys,time
from pathlib import Path
if sys.argv[1:3] == ['node','list']: print('/controller_server')
else:
    with Path(os.environ['SNAPSHOT_PIDS']).open('a') as f: f.write(str(os.getpid())+'\\n')
    time.sleep(60)
''')
    script.chmod(0o755)
    pids = tmp_path/'pids'
    monkeypatch.setenv('SNAPSHOT_PIDS', str(pids))
    monkeypatch.setenv('PATH', str(binary)+os.pathsep+os.environ['PATH'])
    monkeypatch.setattr(snapshots, 'BASE_NODES', ('controller_server',))
    monkeypatch.setitem(snapshots.MODE_NODES, 'navigation', ())
    tasks = SnapshotTasks(tmp_path, .15, mode='navigation', retry_interval=0)
    children = list(tasks.tasks.values())
    try:
        poll_until(tasks, lambda: 'params_controller_server' in tasks.results)
        assert not tasks.results['params_controller_server']['完成']
        poll_until(tasks, lambda: pids.exists() and len(pids.read_text().splitlines()) >= 4)
        children += list(tasks.tasks.values())
        tasks.poll(close=True)
        assert not tasks.tasks
        assert all(process.poll() is not None and stream.closed for process, stream, *_ in children)
        # A killed grandchild may briefly remain a zombie until init reaps it.
        for pid in pids.read_text().splitlines():
            stat = Path('/proc')/pid/'stat'
            try:
                state = stat.read_text().rpartition(') ')[2].split()[0]
            except (FileNotFoundError, ProcessLookupError):
                continue  # Reaped between opening/reading procfs, also a successful cleanup.
            assert state == 'Z'
        attempts = dict(tasks.attempts)
        tasks.poll()
        assert tasks.attempts == attempts  # close is final, including after errors.
    finally:
        tasks.poll(close=True)


@pytest.mark.parametrize('operation', ['write_bytes', 'replace'])
@pytest.mark.parametrize('close_first', [False, True])
def test_promotion_failure_does_not_leave_queries_alive(tmp_path, monkeypatch, operation, close_first):
    binary = tmp_path/'bin'
    binary.mkdir()
    script = binary/'ros2'
    script.write_text('''#!/usr/bin/env python3
import sys,time
if sys.argv[1:3] == ['node','list']: print('/slow')
else: time.sleep(60)
''')
    script.chmod(0o755)
    monkeypatch.setenv('PATH', str(binary)+os.pathsep+os.environ['PATH'])
    monkeypatch.setattr(snapshots, 'BASE_NODES', ('slow',))
    monkeypatch.setitem(snapshots.MODE_NODES, 'mapping', ())
    tasks = SnapshotTasks(tmp_path, 60)
    children = list(tasks.tasks.values())
    original = getattr(Path, operation)
    def full(path, *args, **kwargs):
        if path.name == 'node_list.txt.tmp':
            raise OSError(errno.ENOSPC, 'injected full snapshot filesystem')
        return original(path, *args, **kwargs)
    try:
        children[0][0].wait(timeout=3)
        monkeypatch.setattr(Path, operation, full)
        with pytest.raises(OSError, match='injected full'):
            tasks.poll(close=close_first)
        tasks.poll(close=True)
        assert not tasks.tasks
        assert all(process.poll() is not None and stream.closed for process, stream, *_ in children)
        assert not tasks.results['node_list']['完成']
        assert 'injected full' in tasks.results['node_list']['错误']
        assert not (tmp_path/'node_list.txt').exists()
        assert (tmp_path/'snapshot_attempts/node_list.001.txt').read_text() == '/slow\n'
    finally:
        # Even the unpatched implementation must not leave test processes behind.
        for process, stream, *_ in children:
            snapshots.stop_group(process)
            process.wait()
            stream.close()


def test_late_node_is_retried_and_valid_snapshot_is_retained(tmp_path, monkeypatch):
    binary = tmp_path/'bin'
    binary.mkdir()
    script = binary/'ros2'
    script.write_text('''#!/usr/bin/env python3
import os,sys
from pathlib import Path
if sys.argv[1:3] == ['param','dump']:
    if not Path(os.environ['SNAPSHOT_NODE_READY']).exists():
        print('Node not found')
    else:
        print(sys.argv[-1]+':\\n  ros__parameters:\\n    enabled: true')
else:
    print('/point_lio')
''')
    script.chmod(0o755)
    ready = tmp_path/'ready'
    monkeypatch.setenv('SNAPSHOT_NODE_READY', str(ready))
    monkeypatch.setenv('PATH', str(binary)+os.pathsep+os.environ['PATH'])
    tasks = SnapshotTasks(tmp_path, 2, mode='navigation', retry_interval=.05)
    try:
        deadline = time.monotonic()+5
        while 'params_controller_server' not in tasks.results and time.monotonic()<deadline:
            tasks.poll();time.sleep(.01)
        assert not tasks.results['params_controller_server']['有效']
        assert not (tmp_path/'params_controller_server.yaml').exists()
        ready.touch()
        while not all(tasks.results.get(n,{}).get('有效') for n in tasks.commands) and time.monotonic()<deadline:
            tasks.poll();time.sleep(.01)
        assert all(tasks.results[n]['有效'] for n in tasks.commands)
        assert tasks.results['params_controller_server']['尝试次数'] >= 2
        assert (tmp_path/'params_local_costmap_local_costmap.yaml').is_file()
        before = (tmp_path/'params_controller_server.yaml').read_bytes()
        ready.unlink()
        for _ in range(10):tasks.poll();time.sleep(.01)
        assert (tmp_path/'params_controller_server.yaml').read_bytes() == before
    finally:
        tasks.poll(close=True)
    assert not tasks.tasks


def test_non_git_deployment_identity_preserves_manifest(tmp_path):
    root, out = tmp_path/'source', tmp_path/'evidence'
    root.mkdir();out.mkdir()
    (root/'deployment_manifest.json').write_text('{"build":"example"}')
    save_runtime_identity(root, out)
    result = json.loads((out/'runtime_identity.json').read_text())
    assert len(result['source_files']) == 1
    assert len(result['source_files'][0]['sha256']) == 64
    assert (out/'captured_deployment_manifest.json').read_bytes() == (root/'deployment_manifest.json').read_bytes()
