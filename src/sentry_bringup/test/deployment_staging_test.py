"""Source selection and real local rsync preserve maps while removing stale source."""
import importlib.util
import json
from pathlib import Path
import os
import subprocess
import sys

import pytest

SCRIPTS = Path(__file__).parents[3]/'scripts'
sys.path.insert(0, str(SCRIPTS))
from stage_deployment import stage


def git(root, *args):
    return subprocess.run(['git', '-C', str(root), *args], check=True,
                          capture_output=True, text=True)


def source(tmp_path):
    root = tmp_path/'repo'
    root.mkdir()
    git(root, 'init', '-q')
    (root/'src/example').mkdir(parents=True)
    (root/'scripts').mkdir()
    (root/'nav.sh').write_text('#!/bin/bash\nexit 0\n')
    (root/'src/example/settings.yaml').write_text('value: 1\n')
    (root/'.gitignore').write_text('__pycache__/\n')
    git(root, 'add', '.')
    git(root, '-c', 'user.name=Test', '-c', 'user.email=test@example.invalid', 'commit', '-qm', 'fixture')
    return root


def test_untracked_source_rejected_before_creating_stage(tmp_path):
    root = source(tmp_path)
    (root/'scripts/accidental.py').write_text('pass\n')
    with pytest.raises(ValueError, match='Untracked'):
        stage(root, tmp_path/'stage')
    assert not (tmp_path/'stage').exists()


def test_staging_uses_dirty_bytes_normalizes_modes_and_ignores_caches(tmp_path):
    root = source(tmp_path)
    config = root/'src/example/settings.yaml'
    config.write_text('value: 2\n');config.chmod(0o777)
    cache = root/'scripts/__pycache__'
    cache.mkdir();(cache/'old.pyc').write_bytes(b'stale')
    result = stage(root, tmp_path/'stage')
    assert (tmp_path/'stage/src/example/settings.yaml').read_text() == 'value: 2\n'
    assert result['files']['nav.sh']['mode'] == '0755'
    assert result['files']['src/example/settings.yaml']['mode'] == '0644'
    assert (tmp_path/'stage/src/example/settings.yaml').stat().st_mode & 0o777 == 0o644
    assert not (tmp_path/'stage/scripts/__pycache__').exists()
    assert result['git_status']
    assert json.loads((tmp_path/'stage/deployment_manifest.json').read_text()) == result


def test_tracked_external_symlink_is_not_silently_deployed(tmp_path):
    root = source(tmp_path)
    (root/'src/example/external').symlink_to('/etc/hostname')
    git(root, 'add', 'src/example/external')
    with pytest.raises(ValueError, match='symlinks'):
        stage(root, tmp_path/'stage')


def test_local_rsync_preserves_real_maps_and_removes_obsolete_source(tmp_path):
    root = source(tmp_path)
    staged = tmp_path/'stage'
    stage(root, staged)
    remote = tmp_path/'fake_remote'
    real = remote/'src/sentry_localization/maps/reality'
    real.mkdir(parents=True);(real/'field.yaml').write_text('keep')
    old = remote/'src/example'
    old.mkdir();(old/'obsolete.py').write_text('old')
    subprocess.run(['rsync', '-a', '--delete',
                    '--exclude=/src/sentry_localization/maps/reality/',
                    str(staged)+'/', str(remote)+'/'], check=True, capture_output=True)
    # Protecting a descendant under a wholly missing ancestor requires checking rsync's semantics.
    assert (real/'field.yaml').read_text() == 'keep'
    assert not (old/'obsolete.py').exists()
    assert (remote/'deployment_manifest.json').is_file()


def test_tuning_migration_stages_only_the_new_active_source(tmp_path):
    root = source(tmp_path)
    config = root / 'config'
    for name in ('modules/execution.yaml', 'profiles/first_trial.yaml'):
        path = config / name
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text('schema_version: 1\n')
    git(root, 'add', 'config')
    for path in config.rglob('*.yaml'):
        path.unlink()  # Tracked deletions must not be restored from the index.
    (config / 'tuning.yaml').write_text('schema_version: 2\n')
    with pytest.raises(ValueError, match='Untracked'):
        stage(root, tmp_path / 'not_registered')
    git(root, 'add', 'config/tuning.yaml')  # Disposable fixture index, never the real workspace.
    result = stage(root, tmp_path / 'stage')
    assert {p for p in result['files'] if p.startswith('config/')} == {'config/tuning.yaml'}
    assert (tmp_path / 'stage/config/tuning.yaml').read_bytes() == (config / 'tuning.yaml').read_bytes()


def test_filesystem_that_cannot_apply_modes_is_rejected(tmp_path, monkeypatch):
    root = source(tmp_path)
    original = Path.chmod
    def ignore_executable_mode(path, mode, *args, **kwargs):
        if path.name != 'nav.sh':original(path, mode, *args, **kwargs)
    monkeypatch.setattr(Path, 'chmod', ignore_executable_mode)
    with pytest.raises(ValueError, match='POSIX'):
        stage(root, tmp_path/'stage')
    assert not (tmp_path/'stage').exists()
