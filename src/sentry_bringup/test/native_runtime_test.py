"""P3b: one explicit native terrain revision cold-starts installed mapping nodes; no hardware."""
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import time

import yaml

ROOT = Path(__file__).parents[3]
SOURCES = ROOT / 'config/perception'


def test_explicit_terrain_value_reaches_cold_started_nodes(tmp_path, monkeypatch):
    monkeypatch.setenv('ROS_LOCALHOST_ONLY', '1')
    monkeypatch.setenv('ROS_DOMAIN_ID', '228')
    cli = [sys.executable, '-B', '-m', 'sentry_bringup.plan_cli']
    # One legal tunable change in a complete external terrain fragment.
    terrain = yaml.safe_load((SOURCES / 'terrain.yaml').read_text())
    terrain['terrain_analysis']['ros__parameters']['scanVoxelSize'] = 0.08
    external = tmp_path / 'terrain.yaml'
    external.write_text(yaml.safe_dump(terrain, sort_keys=False))
    document = yaml.safe_load((ROOT / 'src/sentry_config/test/fixtures/tuning_v2.yaml').read_text())
    document['schema_version'] = 3
    document['native'] = {'nav2_sources': {'terrain': str(external)}}
    source = tmp_path / 'native.yaml'
    source.write_text(yaml.safe_dump(document, sort_keys=False))

    bundle, attempt = tmp_path / 'bundle', tmp_path / 'attempt'
    made = subprocess.run(cli + ['plan', '--installed', '--entry', 'first_trial/mapping',
                                 '--config', str(source), '--world', 'trial_native_rt',
                                 '--robot-radius', '.42', '--output', str(bundle)],
                          capture_output=True, text=True, timeout=30)
    assert made.returncode == 0, made.stderr
    report = json.loads(made.stdout)
    assert any(key.startswith('nav2_explicit/') for key in report['plan']['inputs'])
    # The launch never rereads the explicit file once the bundle exists.
    source.unlink()
    child = None
    try:
        with (tmp_path / 'launch.log').open('w') as log:
            child = subprocess.Popen(
                ['ros2', 'launch', 'sentry_bringup', 'planned_entry.launch.py',
                 'bundle:=' + str(bundle), 'attempt_dir:=' + str(attempt)],
                stdout=log, stderr=log, start_new_session=True)
        deadline = time.monotonic() + 25
        while time.monotonic() < deadline:
            if (attempt / 'receipt.json').exists():
                receipt = json.loads((attempt / 'receipt.json').read_text())
                if len(receipt['processes']) == 12:
                    break
            assert child.poll() is None, (tmp_path / 'launch.log').read_text()
            time.sleep(.1)
        else:
            raise AssertionError('Owned mapping processes did not produce their receipt')
        snapshot = tmp_path / 'snapshot.json'
        captured = subprocess.run(cli + ['capture', '--plan', str(bundle), '--receipt',
                                         str(attempt / 'receipt.json'), '--output', str(snapshot),
                                         '--total-timeout', '60',
                                         '--role', 'terrain', '--role', 'terrain_ext'],
                                  capture_output=True, text=True, timeout=90)
        assert captured.returncode == 0, (captured.stderr, snapshot.read_text()[:500])
        compared = subprocess.run(cli + ['compare', '--plan', str(bundle), '--snapshot',
                                         str(snapshot), '--receipt', str(attempt / 'receipt.json'),
                                         '--role', 'terrain', '--role', 'terrain_ext',
                                         '--output', str(tmp_path / 'compare.json')],
                                  capture_output=True, text=True, timeout=30)
        assert compared.returncode == 0, compared.stdout + compared.stderr
        comparison = json.loads(compared.stdout)
        assert comparison['status'] == 'MATCH_IN_SCOPE'
        observed = {(row['node'], row['parameter']): row['expected']
                    for row in comparison['parameters']}
        assert observed[('/terrain_analysis', 'scanVoxelSize')] == 0.08
        assert observed[('/terrain_analysis_ext', 'scanVoxelSize')] == 0.1
        assert child.poll() is None
    finally:
        if child is not None and child.poll() is None:
            os.killpg(child.pid, signal.SIGINT)
            try:
                child.wait(timeout=15)
            except subprocess.TimeoutExpired:
                os.killpg(child.pid, signal.SIGKILL)
                child.wait(timeout=5)
    assert not source.exists()
    stopped = tmp_path / 'stopped.json'
    rejected = subprocess.run(cli + ['capture', '--plan', str(bundle), '--receipt',
                                     str(attempt / 'receipt.json'), '--output', str(stopped)],
                              capture_output=True, text=True, timeout=15)
    assert rejected.returncode != 0 and json.loads(stopped.read_text())['errors']
