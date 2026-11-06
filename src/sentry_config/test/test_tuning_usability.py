"""P1/P2: independent defaults, one active source, explicit migration and legacy CLI output."""
import hashlib
import json
from pathlib import Path
import shutil
import subprocess
import sys

import pytest
import yaml

PACKAGE = Path(__file__).parents[1]
ROOT = PACKAGE.parents[1]
sys.path.insert(0, str(PACKAGE))
from sentry_config.core import ConfigRepository, typed_equal
from sentry_config.cli import check, main
from sentry_config.migration import convert_legacy
from sentry_config.navigation import VALIDATION_OUTPUT

FIXTURES = Path(__file__).parent / 'fixtures'
BASELINE = json.loads((FIXTURES / 'profiles_before_tuning_v2.json').read_text())


@pytest.fixture
def workspace(tmp_path):
    root = tmp_path / 'workspace'
    (root / 'config').mkdir(parents=True)
    shutil.copy2(FIXTURES / 'tuning_v2.yaml', root / 'config/tuning.yaml')
    target = root / VALIDATION_OUTPUT
    target.parent.mkdir(parents=True)
    shutil.copy2(ROOT / VALIDATION_OUTPUT, target)
    return root


def cli(*args):
    return subprocess.run([sys.executable, str(ROOT / 'scripts/params.py'), *map(str, args)],
                          capture_output=True, text=True, timeout=15)


def test_independent_four_profile_values_and_types():
    repository = ConfigRepository(ROOT / 'config')
    for profile, values in BASELINE.items():
        assert typed_equal(repository.resolve(profile).values, values)
    assert not (ROOT / 'config/modules').exists()
    assert repository.version == 5
    assert (ROOT / 'config/profiles').is_dir()


@pytest.mark.parametrize('symlinks', [False, True])
def test_legacy_residue_is_inactive_never_read_or_used_as_fallback(workspace, tmp_path, symlinks):
    root = workspace / 'config'
    legacy = tmp_path / 'legacy'
    shutil.copytree(FIXTURES / 'legacy_tuning', legacy)
    for kind in ('modules', 'profiles'):
        if symlinks:
            (root / kind).symlink_to(legacy / kind, target_is_directory=True)
        else:
            shutil.copytree(legacy / kind, root / kind)
    # Invalid YAML would fail even a permissive parser if it were read.
    (root / 'modules/execution.yaml').write_text('invalid: [')
    (root / 'profiles/custom_invalid.yaml').write_text('schema_version: bad')
    reads = []
    def read(path):
        reads.append(path)
        assert path == root / 'tuning.yaml'
        return path.read_bytes()
    repository = ConfigRepository(root, reader=read)
    for profile, expected in BASELINE.items():
        assert typed_equal(repository.resolve(profile).values, expected)
    assert reads == [root / 'tuning.yaml']
    report = check(workspace)
    assert report['passed'] and report['active_config'] == 'tuning.yaml'
    assert len(report['inactive_legacy_artifacts']) == 2
    (root / 'tuning.yaml').unlink()
    with pytest.raises(FileNotFoundError, match='tuning.yaml'):
        ConfigRepository(root, reader=read)
    if symlinks:
        # A dangling old directory still must not affect the new resolver.
        shutil.rmtree(legacy)
        shutil.copy2(FIXTURES / 'tuning_v2.yaml', root / 'tuning.yaml')
        assert typed_equal(ConfigRepository(root).resolve('first_trial').values, BASELINE['first_trial'])


@pytest.mark.parametrize('command', ['show', 'check'])
def test_missing_active_config_explains_migration_without_fallback(workspace, command):
    root = workspace / 'config'
    for kind in ('modules', 'profiles'):
        shutil.copytree(FIXTURES / 'legacy_tuning' / kind, root / kind)
    (root / 'tuning.yaml').unlink()
    result = cli(command, '--workspace', workspace, '--json')
    assert result.returncode == 1 and not result.stdout
    assert str(root / 'tuning.yaml') in result.stderr
    assert 'no legacy fallback' in result.stderr
    assert 'params convert --legacy-root DIR --output FILE' in result.stderr
    assert 'Traceback' not in result.stderr
    assert not (root / 'tuning.yaml').exists()


def test_comment_text_and_hash_come_from_same_snapshot(workspace):
    root = workspace / 'config'
    path = root / 'tuning.yaml'
    repository = ConfigRepository(root)
    original = repository.resolve('first_trial').explain('execution.command_timeout_s')
    path.write_text(path.read_text().replace('命令接收超时，秒', '测试同源说明，秒', 1))
    old = repository.resolve('first_trial').explain('execution.command_timeout_s')
    fresh = ConfigRepository(root).resolve('first_trial').explain('execution.command_timeout_s')
    assert old == original
    assert old['value'] == fresh['value'] and old['note'] == fresh['note']
    assert old['documentation']['sha256'] != fresh['documentation']['sha256']
    assert '测试同源说明' in fresh['documentation']['excerpt']
    line = fresh['documentation']['line']
    assert path.read_text().splitlines()[line - 1] == fresh['documentation']['yaml_line']


def test_every_default_and_override_has_a_local_short_explanation():
    repository = ConfigRepository(ROOT / 'config')
    for profile in repository.profiles:
        config = repository.resolve(profile)
        for key in config.values:
            doc = config.explain(key)['documentation']
            assert (ROOT / 'config' / doc['file']).is_file() and doc['line'] > 0
            assert doc['excerpt'] and doc['yaml_line'], key


def test_explicit_conversion_preserves_old_custom_profiles_and_does_not_overwrite(tmp_path):
    legacy = tmp_path / 'legacy'
    shutil.copytree(FIXTURES / 'legacy_tuning', legacy)
    (legacy / 'profiles/custom.yaml').write_text(
        'schema_version: 1\nextends: first_trial\nvalues:\n  execution:\n    adapter:\n      publish_rate_hz: 37.0\n')
    hashes = {p: hashlib.sha256(p.read_bytes()).hexdigest() for p in legacy.rglob('*.yaml')}
    output = tmp_path / 'tuning.yaml'
    convert_legacy(legacy, output)
    repository = ConfigRepository(tmp_path)
    for profile, expected in BASELINE.items():
        assert typed_equal(repository.resolve(profile).values, expected)
    assert repository.resolve('custom').values['execution.adapter.publish_rate_hz'] == 37.0
    assert hashes == {p: hashlib.sha256(p.read_bytes()).hexdigest() for p in hashes}
    before = output.read_bytes()
    with pytest.raises(FileExistsError):
        convert_legacy(legacy, output)
    assert output.read_bytes() == before


def test_conversion_validates_all_profiles_before_writing(tmp_path):
    legacy = tmp_path / 'legacy'
    shutil.copytree(FIXTURES / 'legacy_tuning', legacy)
    (legacy / 'profiles/custom.yaml').write_text('schema_version: 1\nextends: missing\nvalues: {}\n')
    output = tmp_path / 'converted.yaml'
    with pytest.raises(ValueError, match='unknown profile'):
        convert_legacy(legacy, output)
    assert not output.exists()


@pytest.mark.parametrize('command', ['show', 'explain', 'diff', 'check'])
def test_legacy_json_and_explicit_format_are_compatible(workspace, command):
    base = [command, '--workspace', workspace]
    if command == 'explain':
        base.append('execution.command_timeout_s')
    legacy = cli(*base, '--json')
    explicit = cli(*base, '--format', 'json')
    assert legacy.returncode == explicit.returncode == 0
    assert json.loads(legacy.stdout) == json.loads(explicit.stdout)
    default = cli(*base)
    assert default.returncode == 0
    if command == 'explain':
        assert json.loads(default.stdout) == json.loads(legacy.stdout)
    else:
        assert default.stdout and not default.stdout.startswith('{')
    conflict = cli(*base, '--json', '--format', 'text')
    assert conflict.returncode == 2 and not conflict.stdout


def test_text_explain_is_read_only_and_separates_source_from_install(workspace, capsys):
    path = workspace / 'config/tuning.yaml'
    before = path.read_bytes()
    result = cli('explain', 'execution.command_timeout_s', '--workspace', workspace, '--format', 'text')
    assert result.returncode == 0 and '命令接收超时' in result.stdout
    assert not result.stderr and '编辑源:' in result.stdout and 'live/READY' in result.stdout
    prefix = workspace / 'install/sentry_config/share/sentry_config/config'
    shutil.copytree(workspace / 'config', prefix)
    installed = cli('explain', 'execution.command_timeout_s', '--workspace', workspace,
                    '--installed', '--format', 'text')
    assert installed.returncode == 0 and '安装副本（勿编辑）' in installed.stdout
    assert path.read_bytes() == before
    assert not (workspace / 'outputs').exists()
    # Preserve the library entry's pre-existing string workspace default too.
    assert main(['show', '--json'], workspace=str(workspace)) == 0
    assert json.loads(capsys.readouterr().out)['config_root'] == str(workspace / 'config')


def test_text_boolean_explanation_does_not_print_numeric_bounds(workspace):
    result = cli('explain', 'localization.pose_adapter.divergence_latch',
                 '--workspace', workspace, '--format', 'text')
    assert result.returncode == 0 and not result.stderr
    assert '类型: bool' in result.stdout
    assert '约束: YAML true/false（严格布尔类型）' in result.stdout
    assert '>= None' not in result.stdout and '> None' not in result.stdout
    assert '发散故障是否锁存' in result.stdout


@pytest.mark.parametrize('args', [
    ['show', '--config', 'anything'],
    ['show', '--install-base', 'anything'],
    ['explain', 'execution.command_timeout_s', '--plan', 'anything'],
    ['generate', '--installed'],
    ['convert', '--legacy-root', 'anything', '--output', 'anything', '--set', 'key=1'],
])
def test_future_or_ambiguous_option_combinations_are_not_accepted(args):
    result = cli(*args)
    assert result.returncode == 2 and not result.stdout
