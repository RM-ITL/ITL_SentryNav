"""Cold-start two explicit data revisions against installed standalone nodes; no hardware."""
import json
import os
from pathlib import Path
import signal
import shutil
import subprocess
import sys
import time

import pytest
import yaml

ROOT = Path(__file__).parents[3]


@pytest.mark.parametrize('layout_version', [2, 3, 4, 5])
def test_explicit_data_changes_need_no_rebuild_and_launch_never_reopens_it(tmp_path, monkeypatch, layout_version):
    monkeypatch.setenv('ROS_LOCALHOST_ONLY', '1')
    monkeypatch.setenv('ROS_DOMAIN_ID', '227')
    cli = [sys.executable, '-B', '-m', 'sentry_bringup.plan_cli']
    source = tmp_path / 'runtime.yaml'
    original = yaml.safe_load((ROOT / 'src/sentry_config/test/fixtures/tuning_v2.yaml').read_text())
    original['schema_version'] = layout_version
    if layout_version >= 4:
        shutil.copytree(ROOT / 'config', tmp_path / 'config')
        source = tmp_path / 'config/tuning.yaml'
        if layout_version == 4:
            # Do not label today's @5 factory as a historical @4 test.
            entry = yaml.safe_load(source.read_text())
            entry['schema_version'] = 4
            for name in ('resources', 'application'):
                unlisted = source.parent / entry.pop(name)
                unlisted.write_text('unreferenced_invalid_yaml: [')
            source.write_text(yaml.safe_dump(entry, sort_keys=False))
        entry_bytes = source.read_bytes()
    for revision, (adapter_hz, gate_hz, timeout) in enumerate([(37.0, 43.0, .4), (31.0, 41.0, .45)]):
        if layout_version < 4:
            original['defaults']['execution']['adapter']['publish_rate_hz'] = adapter_hz
            original['defaults']['execution']['gate']['publish_rate_hz'] = gate_hz
            original['profiles']['standalone_frame']['values']['execution']['command_timeout_s'] = timeout
            source.write_text(yaml.safe_dump(original))
        else:
            source.write_bytes(entry_bytes)
            for relative, keys, value in (
                    ('control/frame_adapter.yaml', ('execution', 'adapter', 'publish_rate_hz'), adapter_hz),
                    ('control/safety_gate.yaml', ('execution', 'gate', 'publish_rate_hz'), gate_hz),
                    ('profiles/standalone_frame.yaml', ('values', 'execution', 'command_timeout_s'), timeout)):
                path = source.parent / relative
                data = yaml.safe_load(path.read_text())
                owner = data
                for key in keys[:-1]:
                    owner = owner[key]
                owner[keys[-1]] = value
                path.write_text(yaml.safe_dump(data))
        assert yaml.safe_load(source.read_text())['schema_version'] == layout_version
        directory = tmp_path / str(revision)
        directory.mkdir()
        bundle, attempt = directory / 'bundle', directory / 'attempt'
        made = subprocess.run(cli + ['plan', '--installed', '--entry', 'standalone_frame', '--config',
                                     str(source), '--output', str(bundle)],
                              capture_output=True, text=True, timeout=25)
        assert made.returncode == 0, made.stderr
        report = json.loads(made.stdout)
        assert report['configuration']['config_origin'] == 'explicit_file'
        # No rebuild, no source/installed edit, and no reread of this now missing file.
        source.unlink()
        child = None
        try:
            with (directory / 'launch.log').open('w') as log:
                child = subprocess.Popen(['ros2', 'launch', 'sentry_bringup', 'planned_entry.launch.py',
                    'bundle:=' + str(bundle), 'attempt_dir:=' + str(attempt)],
                    stdout=log, stderr=log, start_new_session=True)
            deadline = time.monotonic() + 12
            while time.monotonic() < deadline:
                if (attempt / 'receipt.json').exists():
                    receipt = json.loads((attempt / 'receipt.json').read_text())
                    if len(receipt['processes']) == 2:
                        break
                assert child.poll() is None, (directory / 'launch.log').read_text()
                time.sleep(.1)
            else:
                raise AssertionError('Owned standalone processes did not produce their receipt')
            snapshot = directory / 'snapshot.json'
            captured = subprocess.run(cli + ['capture', '--plan', str(bundle), '--receipt',
                str(attempt / 'receipt.json'), '--output', str(snapshot), '--total-timeout', '20'],
                capture_output=True, text=True, timeout=25)
            assert captured.returncode == 0, (captured.stderr, snapshot.read_text())
            compared = subprocess.run(cli + ['compare', '--plan', str(bundle), '--snapshot', str(snapshot),
                '--receipt', str(attempt / 'receipt.json'), '--output', str(directory / 'compare.json')],
                capture_output=True, text=True, timeout=15)
            assert compared.returncode == 0, compared.stdout + compared.stderr
            comparison = json.loads(compared.stdout)
            assert comparison['status'] == 'MATCH_IN_SCOPE'
            rates = {row['node']: row['expected'] for row in comparison['parameters']
                     if row['parameter'] == 'publish_rate_hz'}
            assert rates == {'/cmd_vel_adapter': adapter_hz, '/safety_gate': gate_hz}
            timeouts = [row['expected'] for row in comparison['parameters']
                        if row['parameter'] == 'cmd_vel_timeout_s']
            assert timeouts == [timeout, timeout]
            assert child.poll() is None
        finally:
            if child is not None and child.poll() is None:
                os.killpg(child.pid, signal.SIGINT)
                try:
                    child.wait(timeout=10)
                except subprocess.TimeoutExpired:
                    os.killpg(child.pid, signal.SIGKILL)
                    child.wait(timeout=5)
        assert not source.exists()
        stopped = directory / 'stopped.json'
        rejected = subprocess.run(cli + ['capture', '--plan', str(bundle), '--receipt',
            str(attempt / 'receipt.json'), '--output', str(stopped)],
            capture_output=True, text=True, timeout=10)
        assert rejected.returncode != 0 and json.loads(stopped.read_text())['errors']
