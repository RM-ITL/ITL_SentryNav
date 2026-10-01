"""CLI 的外部动作边界、机器配置优先级、构建依赖拒绝和转发行为。"""

import importlib.util
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys

import pytest

REPO = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(REPO/'scripts'))
import machine_config


def script(path, content):
    path.write_text(content)
    path.chmod(0o755)


@pytest.fixture
def blocked_actions(tmp_path, monkeypatch):
    binary = tmp_path/'bin'
    binary.mkdir()
    log = tmp_path/'actions'
    monkeypatch.setenv('ACTION_LOG', str(log))
    monkeypatch.setenv('PYTHONDONTWRITEBYTECODE', '1')
    for name in ('ssh', 'scp', 'rsync', 'colcon', 'ros2'):
        script(binary/name, '#!/bin/bash\nprintf "%s\\n" "$0 $*" >> "$ACTION_LOG"\nexit 93\n')
    monkeypatch.setenv('PATH', str(binary)+os.pathsep+os.environ['PATH'])
    return log


def nav(*arguments):
    return subprocess.run(['bash', str(REPO/'nav.sh'), *arguments], text=True,
                          capture_output=True, timeout=10)


@pytest.mark.parametrize('command', ['ssh', 'build', 'sync-code', 'migrate', 'pull-slam',
    'export-map', 'deploy-map', 'activate-slam', 'rviz', 'local-rviz', 'raw-rviz',
    'sim-rviz', 'first-trial', 'record', 'doctor', 'verify', 'maps'])
def test_all_help_is_action_free(blocked_actions, command):
    result = nav(command, '--help')
    assert result.returncode == 0, result.stdout+result.stderr
    assert not blocked_actions.exists()


@pytest.mark.parametrize('arguments', [
    ('build', '--unknown'), ('migrate', 'extra'), ('ssh', 'extra'), ('sync-code', '--bad'),
    ('deploy-map', 'valid', 'reality', 'extra'), ('export-map', 'valid', 'invalid'),
    ('pull-slam', '../outside'), ('activate-slam', 'valid', 'simulation'),
    ('build', '--packages-select'), ('build', '--packages-up-to', 'a', '--packages-select', 'b'),
    ('rviz', 'true', '--bad'), ('record', '--mode', 'navigation', '--label', 'valid', '--bad'),
    ('first-trial', 'mapping', '--world', 'trial_x', '--robot-radius', '.42', '--bad'),
    ('doctor', '--mode', 'navigation'), ('verify', '--quick', '--bad'),
    ('maps', 'extra'), ('pull-slam', 'trial_x', '--source', 'invalid'),
    ('pull-slam', 'trial_x', '--from', 'file.yaml'),
    ('deploy-map', 'trial_x', '--from'), ('deploy-map', 'trial_x', '--output', 'dir'),
    ('activate-slam', 'lab', '--as', '../outside')])
def test_invalid_arguments_fail_before_external_actions(blocked_actions, arguments):
    result = nav(*arguments)
    assert result.returncode == 2, result.stdout+result.stderr
    assert not blocked_actions.exists()


@pytest.mark.parametrize('command,args', [('build', []), ('migrate', []), ('sync-code', []),
    ('pull-slam', ['trial_x']), ('export-map', ['trial_x']), ('deploy-map', ['trial_x']),
    ('activate-slam', ['trial_x']), ('maps', []),
    ('pull-slam', ['trial_x', '--source', 'deployed', '--output', 'unused-editor']),
    ('activate-slam', ['lab', '--as', 'trial_lab'])])
def test_dry_run_keeps_remote_paths_literal_and_has_no_actions(blocked_actions, command, args):
    result = nav(command, *args, '--workspace', '~/space dir/$(touch should_not_exist)', '--dry-run')
    assert result.returncode == 0, result.stdout+result.stderr
    assert '~/space dir/$(touch should_not_exist)' in result.stdout
    assert not blocked_actions.exists()


def test_machine_config_precedence_and_validation(tmp_path):
    profile = tmp_path/'custom.json'
    profile.write_text(json.dumps({'host': 'profile-host', 'workspace': '~/profile workspace'}))
    assert machine_config.load(str(profile), environ={})['host'] == 'profile-host'
    env = {'NUC_HOST': 'env-host', 'NUC_SMALL_GICP_DIR': '~/explicit dependency'}
    value = machine_config.load(str(profile), {'host': 'flag-host'}, env)
    assert value['host'] == 'flag-host'
    assert value['small_gicp_dir'] == '~/explicit dependency'
    assert value['workspace'] == '~/profile workspace'
    with pytest.raises(ValueError):
        machine_config.load(str(profile), {'host': '-oProxyCommand=bad'}, {})
    with pytest.raises(ValueError):
        machine_config.load(str(profile), {'workspace': '/bad\nvalue'}, {})


def test_record_forwards_mode_and_exit_code(tmp_path):
    workspace = tmp_path/'workspace'
    (workspace/'scripts').mkdir(parents=True)
    shutil.copy2(REPO/'nav.sh', workspace/'nav.sh')
    shutil.copy2(REPO/'scripts/nav_options.sh', workspace/'scripts/nav_options.sh')
    shutil.copytree(REPO/'scripts/nav', workspace/'scripts/nav')
    script(workspace/'scripts/record_real_evidence.sh', '#!/bin/bash\nprintf "%s\\n" "$@"\nexit 37\n')
    result = subprocess.run(['bash', str(workspace/'nav.sh'), 'record', '--mode', 'navigation',
                             '--label', 'session'], capture_output=True, text=True)
    assert result.returncode == 37
    assert result.stdout.splitlines() == ['--mode', 'navigation', '--label', 'session']


def dependency_repository(path):
    (path/'include/small_gicp').mkdir(parents=True)
    (path/'include/small_gicp/marker.hpp').write_text('// fixture\n')
    (path/'CMakeLists.txt').write_text('# fixture\n')
    def git(*args):
        return subprocess.check_output(['git', '-C', str(path), *args], stderr=subprocess.DEVNULL, text=True).strip()
    git('init', '-q')
    git('add', '.')
    git('-c', 'user.name=Test', '-c', 'user.email=test@example.invalid', 'commit', '-qm', 'fixture')
    return git('rev-parse', 'HEAD')


@pytest.mark.parametrize('case', ['correct', 'wrong_revision', 'dirty', 'missing'])
def test_build_checks_dependency_before_colcon_with_quoted_paths(tmp_path, monkeypatch, case):
    remote = tmp_path/"remote workspace with ' quote"
    checker = remote/'src/small_gicp_relocalization/cmake'
    checker.mkdir(parents=True)
    shutil.copy2(REPO/'src/small_gicp_relocalization/cmake/check_small_gicp.py', checker/'check_small_gicp.py')
    dependency = tmp_path/"small gicp ' source"
    revision = dependency_repository(dependency)
    expected = 'a'*40 if case == 'wrong_revision' else revision
    (checker/'small_gicp_revision.cmake').write_text(f'set(ITL_SMALL_GICP_REVISION "{expected}")\n')
    if case == 'dirty':
        (dependency/'include/small_gicp/marker.hpp').write_text('// changed\n')
    if case == 'missing':
        dependency = tmp_path/'missing'
    binary = tmp_path/'bin'; binary.mkdir()
    script(binary/'ssh', '#!/bin/bash\nexec /bin/bash -s\n')
    log = tmp_path/'colcon_arguments'
    script(binary/'colcon', '#!/bin/bash\nprintf "%s\\n" "$@" > "$COLCON_TEST_LOG"\n')
    setup = tmp_path/'setup file.bash'; setup.write_text(':\n')
    monkeypatch.setenv('PATH', str(binary)+os.pathsep+os.environ['PATH'])
    monkeypatch.setenv('COLCON_TEST_LOG', str(log))
    result = nav('build', '--workspace', str(remote), '--ros-setup', str(setup),
                 '--small-gicp-dir', str(dependency), '--packages-up-to', 'sentry_bringup')
    if case == 'correct':
        assert result.returncode == 0, result.stdout+result.stderr
        arguments = log.read_text().splitlines()
        assert arguments[arguments.index('--packages-up-to')+1] == 'sentry_bringup'
        assert '-DFETCHCONTENT_SOURCE_DIR_SMALL_GICP='+str(dependency) in arguments
    else:
        assert result.returncode != 0
        assert not log.exists()


def test_dependency_pin_is_shared_by_cmake_and_preflight():
    spec = importlib.util.spec_from_file_location('dependency_check', REPO/'src/small_gicp_relocalization/cmake/check_small_gicp.py')
    module = importlib.util.module_from_spec(spec); spec.loader.exec_module(module)
    source = (REPO/'src/small_gicp_relocalization/CMakeLists.txt').read_text()
    assert module.REVISION_FILE.is_file()
    assert 'include(cmake/small_gicp_revision.cmake)' in source
    assert 'GIT_TAG "${ITL_SMALL_GICP_REVISION}"' in source


def test_new_machine_config_is_frozen_but_local_docs_are_not(tmp_path):
    from freeze_workspace import inventory
    (tmp_path/'src').mkdir()
    (tmp_path/'src/source.cpp').write_text('// fixture\n')
    (tmp_path/'config/machines').mkdir(parents=True)
    (tmp_path/'config/machines/nuc.json').write_text('{}\n')
    (tmp_path/'docs/guide').mkdir(parents=True)
    (tmp_path/'docs/guide/local.md').write_text('local only\n')
    files = inventory(tmp_path)
    assert 'config/machines/nuc.json' in files
    assert not any(name.startswith('docs/') for name in files)


def test_package_verification_rejects_success_with_no_test_results(tmp_path):
    import shlex
    (tmp_path/'build/empty_package').mkdir(parents=True)
    command = ('source scripts/verify_new_sentry_nav.sh\nWS_ROOT='+shlex.quote(str(tmp_path))+
               '\ncolcon() { return 0; }\nrun_package_tests empty_package')
    result = subprocess.run(['bash', '-c', command], cwd=REPO, text=True, capture_output=True)
    assert result.returncode != 0
    assert '空测试集' in result.stdout+result.stderr
