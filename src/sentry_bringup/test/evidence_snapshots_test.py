"""Late-starting nodes, failed CLI dumps and cancellation retain honest evidence."""
import importlib.util
import json
import os
from pathlib import Path
import sys
import time

sys.path.insert(0, str(Path(__file__).parents[3]/'scripts'))
from evidence_snapshots import SnapshotTasks, save_runtime_identity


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
