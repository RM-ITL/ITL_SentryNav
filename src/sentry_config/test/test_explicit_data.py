"""Explicit tuning is frozen regular-file data, never a source fallback."""
from pathlib import Path
import os
import sys

import pytest
import yaml

ROOT = Path(__file__).parents[3]
sys.path.insert(0, str(ROOT / 'src/sentry_config'))
from sentry_config.core import ConfigRepository, typed_equal
from sentry_config.data import TuningSource, configuration_info, EXPLICIT_INPUT, MAX_EXPLICIT_BYTES
from sentry_config.plan import InputSnapshot, stable_read


@pytest.fixture
def config(tmp_path):
    path = tmp_path / 'vehicle.yaml'
    path.write_bytes((Path(__file__).parent / 'fixtures/tuning_v2.yaml').read_bytes())
    return path


def test_explicit_data_preserves_all_profiles_and_records_actual_file(config):
    source = TuningSource(config_file=config)
    factory = ConfigRepository(ROOT / 'config')
    for profile in factory.profiles:
        assert typed_equal(source.resolve(profile).values, factory.resolve(profile).values)
    report = source.report('installed')
    assert report['config_origin'] == 'explicit_file' and report['compiler_origin'] == 'installed'
    assert report['input_id'] == EXPLICIT_INPUT and report['path'] == str(config)
    assert report['resolved_path'] == str(config.resolve())
    assert set(source.snapshot.report()) == {EXPLICIT_INPUT}
    with pytest.raises(ValueError, match='preview'):
        source.resolve('first_trial', {'execution.command_timeout_s': .3})


def test_all_profiles_use_one_snapshot_and_later_edit_cannot_change_values(config):
    source = TuningSource(config_file=config)
    old = source.resolve('first_trial').report()
    config.write_text('invalid: [')
    assert source.resolve('first_trial').report() == old
    assert source.resolve('standalone_frame').values['execution.command_timeout_s'] == .5
    with pytest.raises(ValueError):
        source.snapshot.verify()
    with pytest.raises(ValueError, match='Explicit tuning file'):
        TuningSource(config_file=config)


@pytest.mark.parametrize('mutation', [
    lambda d: d.update(resources={'nav2': 'external.yaml'}),
    lambda d: d['defaults']['execution'].update(command_timeout_s=True),
    lambda d: d['defaults']['execution'].update(command_timeout_s=float('nan')),
    lambda d: d['defaults']['localization']['gicp'].update(num_threads=2.0),
    lambda d: d['profiles'].update(custom={'extends': 'missing', 'values': {}}),
    lambda d: d['profiles']['production_sim'].update(values={'execution': {'command_timeout_s': -.2}}),
    lambda d: d['profiles']['first_trial'].update(extends='standalone_frame'),
    lambda d: d['defaults']['navigation'].update(unknown=1.0),
])
def test_invalid_data_and_unused_profiles_are_rejected(config, mutation):
    data = yaml.safe_load(config.read_text())
    mutation(data)
    config.write_text(yaml.safe_dump(data))
    with pytest.raises(ValueError, match='Explicit tuning file'):
        TuningSource(config_file=config)


@pytest.mark.parametrize('kind', ['missing', 'directory', 'fifo', 'device', 'oversized', 'duplicate'])
def test_file_boundary_is_bounded_and_has_no_fallback(tmp_path, kind):
    path = tmp_path / 'data.yaml'
    if kind == 'directory':
        path.mkdir()
    elif kind == 'fifo':
        os.mkfifo(path)
    elif kind == 'device':
        path = Path('/dev/null')
    elif kind == 'oversized':
        path.write_bytes(b' ' * (MAX_EXPLICIT_BYTES + 1))
    elif kind == 'duplicate':
        path.write_text('schema_version: 2\nschema_version: 2\n')
    with pytest.raises(ValueError, match='no fallback'):
        TuningSource(config_file=path)


def test_symlink_identity_and_target_replacement_are_checked(config, tmp_path):
    link = tmp_path / 'active.yaml'
    link.symlink_to(config)
    source = TuningSource(config_file=link)
    report = source.report('installed')
    assert report['path'] == str(link) and report['resolved_path'] == str(config)
    source.snapshot.verify()
    other = tmp_path / 'other.yaml'
    other.write_bytes(config.read_bytes())
    link.unlink()
    link.symlink_to(other)
    with pytest.raises(ValueError, match='changed'):
        source.snapshot.verify()


def test_symlink_exchange_between_read_and_snapshot_is_not_mislabeled(config, tmp_path, monkeypatch):
    import sentry_config.plan as plan
    link = tmp_path / 'active.yaml'
    link.symlink_to(config)
    other = tmp_path / 'other.yaml'
    other.write_bytes(config.read_bytes())
    read = plan.stable_read
    def exchange(path, **kwargs):
        raw = read(path, **kwargs)
        link.unlink()
        link.symlink_to(other)
        return raw
    monkeypatch.setattr(plan, 'stable_read', exchange)
    with pytest.raises(ValueError, match='target changed'):
        InputSnapshot().read('input', link)


def test_fifo_exchange_does_not_block_or_get_read(tmp_path, monkeypatch):
    import sentry_config.plan as plan
    path = tmp_path / 'data'
    path.write_text('regular')
    original = os.open
    def exchange(file, flags, *args, **kwargs):
        assert flags & os.O_NONBLOCK
        path.unlink()
        os.mkfifo(path)
        return original(file, flags, *args, **kwargs)
    monkeypatch.setattr(plan.os, 'open', exchange)
    with pytest.raises(ValueError, match='not a regular file'):
        stable_read(path)


def test_origin_does_not_upgrade_source_or_mix_data(config):
    source = TuningSource(config_file=config)
    doc = dict(mode='installed', inputs=source.snapshot.report())
    assert configuration_info(doc)['config_origin'] == 'explicit_file'
    for bad in (dict(doc, mode='source_preview'), dict(doc, inputs={
            **doc['inputs'], 'config/tuning.yaml': next(iter(doc['inputs'].values()))})):
        with pytest.raises(ValueError, match='exclusive data input'):
            configuration_info(bad)
    legacy = dict(mode='source_preview', inputs={})
    assert configuration_info(legacy)['config_origin'] == 'not_recorded'


def test_read_change_during_stream_detected(tmp_path, monkeypatch):
    """Review gap: a signature change between open and close must reject the read."""
    import sentry_config.plan as plan
    path = tmp_path / 'data'
    path.write_text('stable content')
    real_fstat = os.fstat
    calls = []
    def flaky(fd):
        result = real_fstat(fd)
        calls.append(fd)
        if len(calls) == 2:  # the post-read fstat sees a changed size
            fields = list(result)
            fields[6] += 1
            return os.stat_result(fields)
        return result
    monkeypatch.setattr(plan.os, 'fstat', flaky)
    with pytest.raises(ValueError, match='changed while reading'):
        stable_read(path)


def test_post_read_byte_limit_for_lying_size():
    """Review gap: regular files whose st_size lies (procfs) hit the post-read bound."""
    proc = Path('/proc/version')
    if not proc.is_file():
        pytest.skip('/proc/version unavailable')
    assert proc.stat().st_size == 0
    with pytest.raises(ValueError, match='byte limit'):
        stable_read(proc, max_bytes=8)


def test_configuration_info_legacy_directory_inputs():
    """Review gap: pre-migration bundles with directory-layout config inputs."""
    identity = dict(path='/old/config/modules/execution.yaml',
                    resolved_path='/old/config/modules/execution.yaml', sha256='0' * 64)
    document = dict(mode='installed',
                    inputs={'config/modules/execution.yaml': identity,
                            'config/profiles/competition.yaml': identity})
    info = configuration_info(document)
    assert info['config_origin'] == 'legacy_directory'
    assert info['compiler_origin'] == 'installed'
    assert set(info['inputs']) == {'config/modules/execution.yaml',
                                   'config/profiles/competition.yaml'}
