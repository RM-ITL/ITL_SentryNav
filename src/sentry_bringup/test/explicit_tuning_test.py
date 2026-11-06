"""P3a installed compilation/CLI and stage binding; no ROS initialization or devices."""
import json
import os
from pathlib import Path
import subprocess
import shutil
import sys

import pytest
import yaml

ROOT = Path(__file__).parents[3]


@pytest.mark.parametrize('name', ['sentry_config.mppi_contract', 'sentry_config.native_contracts',
                                 'sentry_config.application', 'sentry_config.localizationgen'])
def test_installed_query_rejects_source_imported_consumer_contract(name):
    # In-memory module-origin substitution only: never edit an install or its symlink target.
    program = ('import importlib,sys; from pathlib import Path; '
               'from sentry_config.plan import InputSnapshot; '
               'from sentry_config.data import require_installed_compiler; '
               'module=importlib.import_module(sys.argv[1]); '
               'module.__file__=str(Path(sys.argv[2])/"not_installed.py"); '
               'require_installed_compiler(InputSnapshot())')
    result = subprocess.run([sys.executable, '-B', '-c', program, name, str(ROOT / 'src')],
                            capture_output=True, text=True, timeout=15)
    assert result.returncode != 0 and 'Source module in installed configuration query: ' + name in result.stderr


def cli(*args, params=False, env=None, expected=0):
    command = [sys.executable, '-B'] + ([str(ROOT / 'scripts/params.py')] if params else
                                      ['-m', 'sentry_bringup.plan_cli'])
    result = subprocess.run(command + list(map(str, args)), env=env, text=True,
                            capture_output=True, timeout=35)
    assert result.returncode == expected, (command, args, result.stdout, result.stderr)
    return result


@pytest.fixture
def data(tmp_path):
    path = tmp_path / 'custom.yaml'
    document = yaml.safe_load((ROOT / 'src/sentry_config/test/fixtures/tuning_v2.yaml').read_text())
    document['defaults']['execution']['adapter']['publish_rate_hz'] = 37.0
    document['defaults']['execution']['gate']['publish_rate_hz'] = 43.0
    document['profiles']['first_trial']['values']['navigation']['validation']['xy_goal_tolerance_m'] = .12
    path.write_text(yaml.safe_dump(document, sort_keys=False))
    (tmp_path / 'trial_explicit.pgm').write_bytes(b'P5\n10 10\n255\n' + bytes([254]) * 100)
    (tmp_path / 'trial_explicit.yaml').write_text(
        'image: trial_explicit.pgm\nresolution: 0.1\norigin: [0.0, 0.0, 0.0]\n'
        'negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n')
    return path


def command(entry, data):
    args = ['plan', '--installed', '--entry', entry, '--robot-radius', '.42']
    if entry.startswith('first_trial/'):
        args += ['--world', 'trial_explicit']
    if entry in ('first_trial/navigation', 'simulation'):
        args += ['--map', str(data.parent / 'trial_explicit.yaml')]
    return args


@pytest.mark.parametrize('entry', [
    'standalone_frame', 'first_trial/navigation', 'first_trial/mapping', 'simulation', 'production_sim',
])
def test_explicit_data_reaches_five_entries_without_changing_factory(entry, data):
    before = (ROOT / 'config/tuning.yaml').read_bytes()
    factory = json.loads(cli(*command(entry, data)).stdout)
    selected = json.loads(cli(*command(entry, data), '--config', data).stdout)
    info = selected['configuration']
    assert info['compiler_origin'] == 'installed' and info['config_origin'] == 'explicit_file'
    assert info['path'] == str(data) and len(info['sha256']) == 64
    assert selected['policy']['status'] == 'supported'
    processes = selected['plan']['processes']
    assert processes.keys() == factory['plan']['processes'].keys()
    assert {k for k in selected['plan']['inputs'] if k.startswith('config/')} == {'config/explicit_tuning.yaml'}
    for role, process in processes.items():
        old = factory['plan']['processes'][role]
        for field in ('package', 'executable', 'remappings', 'arguments'):
            assert process[field] == old[field]
    if entry != 'first_trial/mapping':
        assert processes['adapter']['nodes']['/cmd_vel_adapter']['publish_rate_hz'] == 37.0
        assert processes['gate']['nodes']['/safety_gate']['publish_rate_hz'] == 43.0
    if entry in ('first_trial/navigation', 'production_sim'):
        assert processes['controller']['nodes']['/controller_server']['xy_only_goal_checker.xy_goal_tolerance'] == .12
        assert selected['semantic_sha256'] != factory['semantic_sha256']
    if entry == 'production_sim':
        assert selected['support'] == 'template' and selected['plan']['unresolved']
    assert (ROOT / 'config/tuning.yaml').read_bytes() == before


def test_equal_or_unused_explicit_data_preserves_semantic_hash(data):
    base = command('first_trial/navigation', data)
    factory = json.loads(cli(*base).stdout)
    data.write_bytes((ROOT / 'src/sentry_config/test/fixtures/tuning_v2.yaml').read_bytes())
    selected = json.loads(cli(*base, '--config', data).stdout)
    assert selected['semantic_sha256'] == factory['semantic_sha256']
    document = yaml.safe_load(data.read_text())
    document['defaults']['localization']['gicp']['num_threads'] = 5
    data.write_text(yaml.safe_dump(document))
    unused = json.loads(cli(*base, '--config', data).stdout)
    assert unused['semantic_sha256'] == factory['semantic_sha256']
    assert 'small_gicp_relocalization' in unused['coverage']['disabled_components']


def test_explicit_check_separates_active_values_from_factory_and_uses_installed_parser(data):
    result = json.loads(cli('check', '--installed', '--config', data, '--json', params=True).stdout)
    assert result['passed'] and result['configuration']['config_origin'] == 'explicit_file'
    assert result['factory_default']['differences']['first_trial']
    assert result['factory_default']['active_values_must_equal_factory'] is False
    assert all('/install/' in row['path'] for row in result['implementation'].values())
    assert json.loads(cli('check', '--installed', '--json', params=True).stdout)['passed']
    text = cli('explain', 'execution.adapter.publish_rate_hz', '--installed', '--config', data,
               '--format', 'text', params=True).stdout
    assert str(data) in text and '37.0' in text and '无需重建' in text
    default = json.loads(cli('explain', 'execution.adapter.publish_rate_hz', '--installed',
                            '--config', data, params=True).stdout)
    assert default['parameter']['value'] == 37.0
    grouped = json.loads(cli('show', '--installed', '--config', data, '--group', 'execution',
                            '--json', params=True).stdout)
    assert all(k.startswith('execution.') for k in grouped['values'])


@pytest.mark.parametrize('args', [
    ['plan', '--config', 'missing', '--entry', 'standalone_frame'],
    ['plan', '--installed', '--config', 'missing', '--entry', 'standalone_frame', '--workspace', '.'],
    ['plan', '--installed', '--config', 'missing', '--entry', 'standalone_frame', '--set', 'execution.command_timeout_s=.2'],
    ['show', '--config', 'missing'],
    ['check', '--installed', '--config', 'missing', '--workspace', '.'],
    ['show', '--installed', '--config', 'missing', '--install-base', '.'],
    ['explain', 'execution.command_timeout_s', '--installed', '--config', 'missing', '--set', 'execution.command_timeout_s=.2'],
    ['show', '--installed', '--config', 'missing', '--nav2-file', 'external.yaml', '--robot-radius', '.42'],
    ['explain', '--plan', 'missing', '--config', 'missing', '--installed'],
    ['generate', '--config', 'missing'],
])
def test_illegal_combinations_are_usage_errors_without_stdout(args):
    result = cli(*args, params=True, expected=2)
    assert not result.stdout


@pytest.mark.parametrize('options', [[], ['--scope', 'execution', '--bench']])
def test_execution_accepts_config_option_but_missing_data_never_falls_back(options):
    result = cli('plan', '--installed', '--config', 'missing', *options, params=True, expected=1)
    assert not result.stdout and 'no fallback' in result.stderr


def test_source_import_cannot_become_executable_by_selecting_explicit_data(data):
    env = dict(os.environ)
    env['PYTHONPATH'] = os.pathsep.join([str(ROOT / 'src/sentry_config'),
        str(ROOT / 'src/sentry_bringup'), env.get('PYTHONPATH', '')])
    result = cli(*command('standalone_frame', data), '--config', data, env=env, expected=1)
    assert 'Source module' in result.stderr and not result.stdout
    query = cli('show', '--installed', '--config', data, params=True, env=env, expected=1)
    assert 'Source module' in query.stderr and not query.stdout


def test_freeze_original_change_native_explanation_and_bundle_tamper(data, tmp_path):
    bundle = tmp_path / 'bundle'
    report = json.loads(cli(*command('standalone_frame', data), '--config', data, '--output', bundle).stdout)
    data.write_text('invalid: [')
    loaded = json.loads(cli('explain', '--plan', bundle).stdout)
    assert loaded['semantic_sha256'] == report['semantic_sha256']
    text = cli('explain', '--plan', bundle, '--role', 'adapter', '--node', '/cmd_vel_adapter',
               '--parameter', 'publish_rate_hz', '--format', 'text').stdout
    assert str(data) in text and '37.0' in text and 'explicit_file' in text
    cli(*command('standalone_frame', data), '--config', data, expected=1)
    parameters = bundle / 'parameters/adapter.yaml'
    parameters.write_text(parameters.read_text().replace('37.0', '38.0'))
    invalid = cli('explain', '--plan', bundle, expected=1)
    assert 'hash mismatch' in invalid.stderr


@pytest.mark.parametrize('limit', [.30, .60, 1.20])
def test_first_trial_numeric_settings_are_not_rewritten_or_independently_capped(data, limit):
    document = yaml.safe_load(data.read_text())
    document['profiles']['first_trial']['values']['execution']['gate']['max_planar_speed_mps'] = limit
    document['profiles']['first_trial']['values']['navigation']['validation']['controller_axis_speed_mps'] = limit
    data.write_text(yaml.safe_dump(document))
    report = json.loads(cli(*command('first_trial/navigation', data), '--config', data).stdout)
    assert report['policy']['status'] == 'supported'
    assert all(row['通过'] for row in report['policy']['checks'])
    assert report['support'] == 'executable'
    assert report['plan']['processes']['gate']['nodes']['/safety_gate']['max_planar_speed_mps'] == limit
    assert report['plan']['processes']['controller']['nodes']['/controller_server']['FollowPath.vx_max'] == limit


def test_production_children_inherit_frozen_data_without_reopening_file(data, tmp_path):
    from sentry_config.plan import load_bundle, materialize
    from sentry_config.resources import bind_resource
    from sentry_bringup.entry import validate_entry
    bundle = tmp_path / 'template'
    cli(*command('production_sim', data), '--config', data, '--output', bundle)
    parent = load_bundle(bundle)
    data.unlink()
    # Pure binding fixture; no PTY allocation or device open occurs in this test.
    bridge = bind_resource(parent, 'pty', path='/dev/pts/99999', producer='sim_production_fixture',
                           evidence={'kind': 'offline_binding_fixture'})
    child = bind_resource(bridge, 'map_yaml', path=tmp_path / 'trial_explicit.yaml',
                          producer='sim_production_fixture', evidence={'kind': 'offline_map_fixture'})
    validate_entry(child, inspect=True)
    assert bridge.document['parent'] == parent.semantic_sha256
    assert child.document['parent'] == bridge.semantic_sha256
    assert child.document['inputs'] == parent.document['inputs']
    assert child.document['processes'] == parent.document['processes']
    materialize(child, tmp_path / 'child')
    assert not load_bundle(tmp_path / 'child').document['unresolved']


def test_first_trial_dry_run_consumes_explicit_file_and_reports_clean_input_errors(data):
    command = [sys.executable, '-B', str(ROOT / 'scripts/new_sentry_trial.py'), 'mapping',
               '--world', 'trial_p3a_dry_run_20261014', '--robot-radius', '.42', '--dry-run', '--config', str(data)]
    result = subprocess.run(command, capture_output=True, text=True, timeout=30)
    assert result.returncode == 0, result.stderr
    report = json.loads(result.stdout)
    assert report['参数来源']['config_origin'] == 'explicit_file'
    assert 'planned_entry.launch.py' in report['启动']
    data.unlink()
    failed = subprocess.run(command, capture_output=True, text=True, timeout=30)
    assert failed.returncode == 1 and 'Traceback' not in failed.stderr and not failed.stdout


def test_modular_parameter_report_records_the_referenced_file_not_only_the_entry(tmp_path):
    config = tmp_path / 'config'
    shutil.copytree(ROOT / 'config', config)
    source = config / 'control/frame_adapter.yaml'
    source.write_text(source.read_text().replace('publish_rate_hz: 50.0', 'publish_rate_hz: 37.0'))
    bundle = tmp_path / 'bundle'
    cli('plan', '--installed', '--entry', 'standalone_frame', '--config', config / 'tuning.yaml', '--output', bundle)
    args = ('explain', '--plan', bundle, '--role', 'adapter', '--node', '/cmd_vel_adapter', '--parameter', 'publish_rate_hz')
    selected = json.loads(cli(*args).stdout)['parameter']
    assert selected['value'] == 37.0
    assert selected['maintenance_sources'][0]['file'] == str(source)
    assert selected['maintenance_sources'][0]['snapshot_path'] == str(source)
    shutil.rmtree(config)  # Only this test's private copy; the bundle owns its values/trace.
    assert json.loads(cli(*args).stdout)['parameter'] == selected
