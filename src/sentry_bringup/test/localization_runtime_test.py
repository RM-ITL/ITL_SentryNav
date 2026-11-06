"""P3b second sub-batch: one explicit Point-LIO voxel cold-starts installed mapping nodes; no hardware."""
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import time

import yaml

ROOT = Path(__file__).parents[3]
CONFIG = ROOT / 'config/localization'
sys.path.insert(0, str(ROOT / 'src/sentry_config/test'))
from parameter_services import ParameterServices


def test_explicit_point_lio_voxel_reaches_cold_started_node(tmp_path, monkeypatch):
    monkeypatch.setenv('ROS_LOCALHOST_ONLY', '1')
    monkeypatch.setenv('ROS_DOMAIN_ID', '229')
    cli = [sys.executable, '-B', '-m', 'sentry_bringup.plan_cli']
    # One legal tunable change in a complete external Point-LIO file (mapping uses the non-sim file).
    lio = yaml.safe_load((CONFIG / 'point_lio_mid360.yaml').read_text())
    lio['/**']['ros__parameters']['filter_size_surf'] = 0.3
    external = tmp_path / 'point_lio.yaml'
    external.write_text(yaml.safe_dump(lio, sort_keys=False))
    document = yaml.safe_load((ROOT / 'src/sentry_config/test/fixtures/tuning_v2.yaml').read_text())
    document['schema_version'] = 3
    document['native'] = {'localization_sources': {'point_lio': str(external)}}
    source = tmp_path / 'native.yaml'
    source.write_text(yaml.safe_dump(document, sort_keys=False))

    bundle, attempt = tmp_path / 'bundle', tmp_path / 'attempt'
    made = subprocess.run(cli + ['plan', '--installed', '--entry', 'first_trial/mapping',
                                 '--config', str(source), '--world', 'trial_native_rt_lio',
                                 '--robot-radius', '.42', '--output', str(bundle)],
                          capture_output=True, text=True, timeout=30)
    assert made.returncode == 0, made.stderr
    report = json.loads(made.stdout)
    assert any(key.startswith('localization_explicit/') for key in report['plan']['inputs'])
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
                                         '--total-timeout', '60', '--role', 'point_lio', '--role', 'scan_gate'],
                                  capture_output=True, text=True, timeout=90)
        assert captured.returncode == 0, (captured.stderr, snapshot.read_text()[:500])
        compared = subprocess.run(cli + ['compare', '--plan', str(bundle), '--snapshot',
                                         str(snapshot), '--receipt', str(attempt / 'receipt.json'),
                                         '--role', 'point_lio', '--role', 'scan_gate',
                                         '--output', str(tmp_path / 'compare.json')],
                                  capture_output=True, text=True, timeout=30)
        assert compared.returncode == 0, compared.stdout + compared.stderr
        comparison = json.loads(compared.stdout)
        assert comparison['status'] == 'MATCH_IN_SCOPE'
        observed = {(row['node'], row['parameter']): row['expected']
                    for row in comparison['parameters']}
        assert observed[('/point_lio', 'filter_size_surf')] == 0.3
        assert observed[('/point_lio', 'filter_size_map')] == 0.5
        assert type(observed[('/mapping_scan_gate', 'min_valid_ranges')]) is int
        assert observed[('/mapping_scan_gate', 'min_valid_ranges')] == 3
        assert child.poll() is None
        # P4：构造期只读契约在真实冷启动节点上成立——冷启动值生效、运行 set 拒绝。
        services = ParameterServices()
        try:
            got = services.get('/pose_adapter', 'lio_timeout_s')
            assert type(got) is float and got == 0.5, got
            for node, name, value in (('/pose_adapter', 'lio_timeout_s', 0.4),
                                      ('/point_lio', 'filter_size_surf', 0.4),
                                      ('/point_lio', 'preprocess.blind', 0.2)):
                result = services.set(node, name, value)
                assert result.successful is False and 'read-only' in result.reason, (node, name, result)
            assert services.get('/point_lio', 'filter_size_surf') == 0.3
        finally:
            services.close()
    finally:
        if child is not None and child.poll() is None:
            os.killpg(child.pid, signal.SIGINT)
            try:
                child.wait(timeout=15)
            except subprocess.TimeoutExpired:
                os.killpg(child.pid, signal.SIGKILL)
                child.wait(timeout=5)
    assert not source.exists()
