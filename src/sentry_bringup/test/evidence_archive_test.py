"""Current-byte checks and source-preserving transfers with real SQLite/rsync."""

import hashlib
import json
import os
from pathlib import Path
import subprocess
import sys

import pytest

SCRIPTS = Path(__file__).parents[3] / 'scripts'
sys.path.insert(0, str(SCRIPTS))
from bag_contents_test import shard, metadata
from check_bag_contents import RAW_TYPES, LOCALIZATION, NAVIGATION, TOPIC_TYPES
from evidence.inventory import snapshot
from evidence.report import assess
from evidence.transfer import Source, transfer, run, write_json
from evidence_snapshots import BASE_NODES, MODE_NODES, LIFECYCLE_NODES, IDENTITY_PACKAGES


def experiment(root, *, missing_action=False):
    root.mkdir()
    bag = root / 'bag'
    bag.mkdir()
    topics = dict(RAW_TYPES)
    topics.update({name: TOPIC_TYPES[name] for name in LOCALIZATION + NAVIGATION})
    if missing_action:
        topics.pop('/navigate_to_pose/_action/status')
    shard(bag / 'bag_0.db3', topics.items())
    metadata(bag)
    manifest = {'mode': 'navigation', 'state': 'VERIFIED', 'ready_once': True, 'failures': [],
                'recorder_exit_code': 0, 'bag_shards': [
        {'name': 'bag_0.db3', 'size_bytes': (bag / 'bag_0.db3').stat().st_size}], 'snapshots': {}}
    (root / 'snapshot_attempts').mkdir()
    for node in BASE_NODES + MODE_NODES['navigation']:
        name = 'params_' + node.replace('/', '_')
        content = json.dumps({node: {'ros__parameters': {'use_sim_time': False}}})
        (root / (name + '.yaml')).write_text(content)
        if node in LIFECYCLE_NODES:
            attempt = Path('snapshot_attempts') / (name + '.001.yaml')
            (root / attempt).write_text(content)
            state = {'configured': True, 'exit_code': 0, 'output': 'inactive [2]\n'}
            (root / attempt.with_suffix('.lifecycle.json')).write_text(json.dumps({'before': state, 'after': state}))
            manifest['snapshots'][name] = {'retained_snapshot': {'file': name + '.yaml', 'attempt_file': str(attempt)}}
    (root / 'manifest.json').write_text(json.dumps(manifest))
    fingerprint = {'path': '/fixture/artifact', 'size_bytes': 7, 'sha256': hashlib.sha256(b'fixture').hexdigest()}
    identity = {'recorded_at': '2026-10-01T01:00:00+08:00', 'errors': [], 'source_files': [fingerprint],
                'installed_packages': {name: {'version': '1.0', 'prefix': '/fixture', 'package_xml': fingerprint,
                                              'files': [fingerprint]} for name in IDENTITY_PACKAGES}}
    (root / 'runtime_identity.json').write_text(json.dumps(identity))
    (root / 'events.log').write_text('2026-10-01T01:00:00+08:00 fixture\n')
    return root


def test_valid_experiment_reports_independent_layers_without_modifying_source(tmp_path):
    source = experiment(tmp_path / 'run')
    before = snapshot(source)
    report = assess(source)
    assert report['passed'] and report['mode_usable'] and report['content_complete']
    assert not report['layers']['identity']['process_identity_proven']
    assert snapshot(source)['sha256'] == before['sha256']


def test_missing_action_preserves_raw_and_database_success(tmp_path):
    source = experiment(tmp_path / 'run', missing_action=True)
    report = assess(source)
    assert report['raw_usable'] and report['content_complete']
    assert not report['mode_usable'] and not report['passed']
    assert any('_action/status' in error for error in report['layers']['mode_topics']['errors'])


def test_readable_bag_does_not_hide_failed_acquisition(tmp_path):
    source = experiment(tmp_path / 'run')
    path = source / 'manifest.json'
    manifest = json.loads(path.read_text())
    manifest.update(state='FAILED', ready_once=False, failures=['input never ready'])
    path.write_text(json.dumps(manifest))
    report = assess(source)
    assert report['content_complete'] and report['mode_usable']
    assert not report['passed'] and not report['layers']['acquisition']['passed']


@pytest.mark.parametrize('damage', ['truncate', 'empty_metadata', 'stale_manifest', 'pending_wal'])
def test_recorded_verified_cannot_override_current_damage(tmp_path, damage):
    source = experiment(tmp_path / 'run')
    if damage == 'truncate':
        with (source / 'bag/bag_0.db3').open('r+b') as stream:
            stream.truncate(4000)
    elif damage == 'empty_metadata':
        (source / 'bag/metadata.yaml').write_bytes(b'')
    elif damage == 'pending_wal':
        (source / 'bag/bag_0.db3-wal').write_bytes(b'pending')
    else:
        manifest = json.loads((source / 'manifest.json').read_text())
        manifest['bag_shards'][0]['size_bytes'] += 1
        (source / 'manifest.json').write_text(json.dumps(manifest))
    before = snapshot(source)
    report = assess(source)
    assert not report['content_complete'] and not report['passed']
    assert report['layers']['recorded_manifest']['recorded_state'] == 'VERIFIED'
    assert snapshot(source)['sha256'] == before['sha256']


@pytest.mark.parametrize('damage', ['unconfigured', 'changed_dump', 'wrong_node', 'identity_error', 'identity_garbage'])
def test_parameter_and_identity_evidence_is_checked_beyond_file_presence(tmp_path, damage):
    source = experiment(tmp_path / 'run')
    if damage == 'unconfigured':
        path = source / 'snapshot_attempts/params_controller_server.001.lifecycle.json'
        state = json.loads(path.read_text())
        state['after']['output'] = 'unconfigured [1]'
        path.write_text(json.dumps(state))
    elif damage == 'changed_dump':
        (source / 'params_controller_server.yaml').write_text('controller_server:\n  ros__parameters:\n    x: 5\n')
    elif damage == 'wrong_node':
        (source / 'params_point_lio.yaml').write_text('wrong_node:\n  ros__parameters:\n    x: 5\n')
    elif damage == 'identity_error':
        (source / 'runtime_identity.json').write_text('{"error":"capture failed"}')
    else:
        (source / 'runtime_identity.json').write_text('{"any":"nonempty object"}')
    report = assess(source)
    assert report['mode_usable'] and report['content_complete'] and not report['passed']


def test_real_rsync_archive_is_repeatable_and_does_not_mutate_source(tmp_path):
    original = experiment(tmp_path / "run ' literal $(never_execute)")
    (original / 'empty_directory').mkdir()
    before = snapshot(original)
    destination = tmp_path / 'archive with spaces'
    ledger, report = transfer(Source(original), destination)
    assert ledger['state'] == 'COMPLETE' and report['passed']
    assert snapshot(destination / 'data')['sha256'] == before['sha256']
    assert snapshot(original)['sha256'] == before['sha256']
    second, report = transfer(Source(original), destination)
    assert second['state'] == 'COMPLETE' and report['passed']


def test_interrupted_copy_resumes_but_never_promotes_a_partial_directory(tmp_path):
    original = experiment(tmp_path / 'run')
    class InterruptedSource(Source):
        def copy(self, inventory, staging, partial):
            (staging / 'manifest.json').write_bytes(b'partial')
            raise InterruptedError('test transfer interruption')
    destination = tmp_path / 'archive'
    with pytest.raises(InterruptedError):
        transfer(InterruptedSource(original), destination)
    assert not (destination / 'data').exists()
    assert json.loads((destination / 'transfer.json').read_text())['state'] == 'INTERRUPTED'
    assert (destination / 'incoming/manifest.json').read_bytes() == b'partial'
    ledger, _ = transfer(Source(original), destination)
    assert ledger['state'] == 'COMPLETE'
    assert snapshot(original)['sha256'] == snapshot(destination / 'data')['sha256']


def test_bad_experiment_is_preserved_as_complete_transfer_with_failed_assessment(tmp_path):
    original = experiment(tmp_path / 'run')
    (original / 'bag/metadata.yaml').write_bytes(b'')
    ledger, report = transfer(Source(original), tmp_path / 'archive')
    assert ledger['transfer_verified'] and ledger['state'] == 'COMPLETE'
    assert not ledger['assessment_passed'] and not report['content_complete']
    assert (original / 'bag/metadata.yaml').exists()
    assert snapshot(original)['sha256'] == snapshot(tmp_path / 'archive/data')['sha256']


def test_source_changed_during_copy_requires_new_destination(tmp_path):
    original = experiment(tmp_path / 'run')
    class ChangingSource(Source):
        def copy(self, inventory, staging, partial):
            super().copy(inventory, staging, partial)
            (original / 'events.log').write_text('changed during transfer')
    destination = tmp_path / 'archive'
    with pytest.raises(ValueError, match='Source changed'):
        transfer(ChangingSource(original), destination)
    assert not (destination / 'data').exists()
    with pytest.raises(ValueError, match='different or changed'):
        transfer(Source(original), destination)


def test_final_archive_is_never_overwritten_after_tampering(tmp_path):
    original = experiment(tmp_path / 'run')
    destination = tmp_path / 'archive'
    transfer(Source(original), destination)
    (destination / 'data/events.log').write_text('user edit')
    with pytest.raises(ValueError, match='refusing to overwrite'):
        transfer(Source(original), destination)
    assert (destination / 'data/events.log').read_text() == 'user edit'


def test_write_failure_keeps_original_and_recoverable_copy(tmp_path, monkeypatch):
    original = experiment(tmp_path / 'run')
    before = snapshot(original)
    destination = tmp_path / 'archive'
    import evidence.transfer as module
    real_write = module.write_json
    def disk_full(path, value):
        if path.name == 'assessment.json':
            raise OSError(28, 'injected disk full')
        real_write(path, value)
    monkeypatch.setattr(module, 'write_json', disk_full)
    with pytest.raises(OSError):
        transfer(Source(original), destination)
    assert snapshot(original)['sha256'] == before['sha256']
    assert snapshot(destination / 'data')['sha256'] == before['sha256']
    monkeypatch.setattr(module, 'write_json', real_write)
    assert transfer(Source(original), destination)[0]['state'] == 'COMPLETE'


def test_existing_destination_and_nested_source_are_rejected(tmp_path):
    source = experiment(tmp_path / 'run')
    with pytest.raises(ValueError, match='contain each other'):
        transfer(Source(source), source / 'archive')
    destination = tmp_path / 'occupied'
    destination.mkdir()
    (destination / 'important').write_text('preserve')
    with pytest.raises(ValueError, match='empty dedicated archive'):
        transfer(Source(source), destination)
    assert (destination / 'important').read_text() == 'preserve'


def test_source_links_are_rejected_without_following_them(tmp_path):
    source = experiment(tmp_path / 'run')
    (source / 'outside').symlink_to(tmp_path)
    with pytest.raises(ValueError, match='Links and special files'):
        snapshot(source)


def test_subprocess_timeout_reaps_child_group(tmp_path):
    import time
    pidfile = tmp_path / 'child.pid'
    program = "import subprocess,time,sys; p=subprocess.Popen([sys.executable,'-c','import time;time.sleep(60)']);open(sys.argv[1],'w').write(str(p.pid));time.sleep(60)"
    with pytest.raises(subprocess.TimeoutExpired):
        run([sys.executable, '-c', program, str(pidfile)], timeout=.4)
    pid = int(pidfile.read_text())
    for _ in range(50):
        path = Path('/proc') / str(pid) / 'stat'
        try:
            state = path.read_text().split(') ')[1]
        except FileNotFoundError:
            break  # A successfully reaped child can disappear during observation.
        if state.startswith('Z'):
            break
        time.sleep(.02)
    else:
        pytest.fail('Transfer child survived timeout')


def test_cli_help_and_invalid_arguments_cannot_start_ssh(tmp_path):
    fake = tmp_path / 'ssh'
    fake.write_text('#!/bin/sh\nexit 99\n')
    fake.chmod(0o755)
    env = dict(os.environ, PATH=str(tmp_path) + os.pathsep + os.environ['PATH'])
    for args, expected in [(['fetch', '--help'], 0), (['fetch', '-bad', '/x', '/y'], 2)]:
        result = subprocess.run([sys.executable, str(SCRIPTS / 'evidence_tool.py'), *args],
                                env=env, capture_output=True, text=True, timeout=10)
        assert result.returncode == expected, result.stderr


def test_fetch_uses_real_rsync_over_fake_ssh_without_network(tmp_path, monkeypatch):
    """Execute exactly the SSH/rsync protocol locally, including shell quoting."""
    source = experiment(tmp_path / "remote ' data $(literal)")
    binary = tmp_path / 'bin'
    binary.mkdir()
    ssh = binary / 'ssh'
    ssh.write_text('''#!/usr/bin/env python3
import os,sys
args=sys.argv[1:]
while args and args[0].startswith('-'):
    option=args.pop(0)
    if option=='--':break
    if option in ('-o','-p','-l'):args.pop(0)
host=args.pop(0)
assert host in ('fixture@offline.invalid','offline.invalid'),host
os.execv('/bin/sh',['sh','-c',' '.join(args)])
''')
    ssh.chmod(0o755)
    monkeypatch.setenv('PATH', str(binary) + os.pathsep + os.environ['PATH'])
    before = snapshot(source)
    ledger, report = transfer(Source(source, host='fixture@offline.invalid'), tmp_path / 'archive')
    assert ledger['transfer_verified'] and report['passed']
    assert snapshot(source)['sha256'] == before['sha256']
    assert snapshot(tmp_path / 'archive/data')['sha256'] == before['sha256']


def test_atomic_report_write_failure_preserves_previous_report(tmp_path, monkeypatch):
    target = tmp_path / 'report.json'
    write_json(target, {'old': True})
    import evidence.transfer as module
    def fail_replace(*_):
        raise OSError(28, 'injected full disk')
    monkeypatch.setattr(module.os, 'replace', fail_replace)
    with pytest.raises(OSError):
        write_json(target, {'new': True})
    assert json.loads(target.read_text()) == {'old': True}
    assert list(tmp_path.iterdir()) == [target]


def test_mode_topics_with_wrong_wire_type_are_not_accepted(tmp_path):
    import sqlite3
    source = experiment(tmp_path / 'run')
    with sqlite3.connect(source / 'bag/bag_0.db3') as database:
        database.execute("UPDATE topics SET type='std_msgs/msg/String' WHERE name='/cmd_vel'")
    metadata(source / 'bag')
    report = assess(source)
    assert report['raw_usable'] and not report['mode_usable']
    assert '必要话题类型错误：/cmd_vel' in report['layers']['mode_topics']['errors']


def test_live_archive_lock_prevents_a_second_writer(tmp_path):
    from evidence.transfer import archive_lock
    source = experiment(tmp_path / 'run')
    destination = tmp_path / 'archive'
    destination.mkdir()
    with archive_lock(destination):
        with pytest.raises(ValueError, match='Another transfer'):
            transfer(Source(source), destination)
    assert not (destination / 'incoming').exists()
