"""P3b second sub-batch: explicit native localization sources through the compiler; no ROS graph."""
import json
from pathlib import Path
import subprocess
import sys

import pytest
import yaml

ROOT = Path(__file__).parents[3]
CONFIG = ROOT / 'config'
ASSETS = yaml.safe_load((CONFIG / 'resources.yaml').read_text())['assets']


def cli(*args, expected=0):
    command = [sys.executable, '-B', str(ROOT / 'scripts/params.py')]
    result = subprocess.run(command + list(map(str, args)), text=True,
                            capture_output=True, timeout=90)
    assert result.returncode == expected, (args, result.stdout, result.stderr)
    return result


def source(name):
    return yaml.safe_load((CONFIG / ASSETS['sentry_localization/config/' + name]).read_text())


def make_config(tmp_path, sources):
    document = yaml.safe_load((ROOT / 'src/sentry_config/test/fixtures/tuning_v2.yaml').read_text())
    document['schema_version'] = 3
    document['native'] = {'localization_sources': sources}
    path = tmp_path / 'native_localization.yaml'
    path.write_text(yaml.safe_dump(document, sort_keys=False))
    return path


def external_file(tmp_path, name, document):
    path = tmp_path / name
    path.write_text(yaml.safe_dump(document, sort_keys=False))
    return path


@pytest.fixture
def world(tmp_path):
    (tmp_path / 'trial_native.pgm').write_bytes(b'P5\n10 10\n255\n' + bytes([254]) * 100)
    (tmp_path / 'trial_native.yaml').write_text(
        'image: trial_native.pgm\nresolution: 0.1\norigin: [0.0, 0.0, 0.0]\n'
        'negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n')
    return tmp_path


def command(entry, tmp_path):
    args = ['plan', '--installed', '--entry', entry, '--robot-radius', '.42']
    if entry.startswith('first_trial/'):
        args += ['--world', 'trial_native']
    if entry in ('first_trial/navigation', 'simulation'):
        args += ['--map', str(tmp_path / 'trial_native.yaml')]
    return args


def test_legal_lio_tunable_reaches_plan_and_bundle(world):
    document = source('point_lio_mid360.yaml')
    document['/**']['ros__parameters']['filter_size_surf'] = 0.3
    external = external_file(world, 'point_lio.yaml', document)
    config = make_config(world, {'point_lio': str(external)})
    result = cli(*command('first_trial/navigation', world), '--config', config,
                 '--output', world / 'bundle')
    document = json.loads(result.stdout)
    node = document['plan']['processes']['point_lio']['nodes']['/point_lio']
    assert node['filter_size_surf'] == 0.3
    # Other protected LIO values still come from the factory file.
    assert node['filter_size_map'] == 0.5
    assert node['common.lid_topic'] == '/sensor/mid360/lidar'
    explicit_inputs = [key for key in document['plan']['inputs']
                       if key.startswith('localization_explicit/')]
    assert explicit_inputs == ['localization_explicit/point_lio']
    assert len(document['plan']['inputs'][explicit_inputs[0]]['sha256']) == 64
    materialized = yaml.safe_load((world / 'bundle/parameters/point_lio.yaml').read_text())
    assert materialized['/point_lio']['ros__parameters']['filter_size_surf'] == 0.3
    selected = json.loads(cli('explain', '--plan', world / 'bundle', '--role', 'point_lio',
                              '--node', '/point_lio', '--parameter', 'filter_size_surf').stdout)['parameter']
    import hashlib
    origin = selected['maintenance_sources'][0]
    assert origin['file'] == str(external) and '0.3' in origin['yaml_line']
    assert origin['sha256'] == hashlib.sha256(external.read_bytes()).hexdigest()
    external.unlink()
    config.unlink()
    frozen = json.loads(cli('explain', '--plan', world / 'bundle', '--role', 'point_lio',
                            '--node', '/point_lio', '--parameter', 'filter_size_surf').stdout)['parameter']
    assert frozen == selected


def test_protected_lio_change_rejected(world):
    document = source('point_lio_mid360.yaml')
    document['/**']['ros__parameters']['common']['lid_topic'] = '/evil/lidar'
    external = external_file(world, 'bad_lio.yaml', document)
    config = make_config(world, {'point_lio': str(external)})
    result = cli(*command('first_trial/navigation', world), '--config', config, expected=1)
    assert 'structural/entry-derived value conflict' in result.stderr and 'common.lid_topic' in result.stderr


def test_self_filter_explicit_numeric_data_reaches_consumer(world):
    equal = source('self_filter_chassis_520_near.yaml')
    external = external_file(world, 'self_filter_equal.yaml', equal)
    config = make_config(world, {'self_filter': str(external)})
    cli(*command('first_trial/navigation', world), '--config', config)
    changed = source('self_filter_chassis_520_near.yaml')
    changed['/**']['ros__parameters']['preprocess']['self_filter_cylinders'] = [0.0, 0.0, 0.9, 0.31, 0.52]
    external = external_file(world, 'self_filter_changed.yaml', changed)
    config = make_config(world, {'self_filter': str(external)})
    result = cli(*command('first_trial/navigation', world), '--config', config)
    parameters = json.loads(result.stdout)['plan']['processes']['point_lio']['nodes']['/point_lio']
    assert parameters['preprocess.self_filter_cylinders'] == [0.0, 0.0, 0.9, 0.31, 0.52]
    # No hardware/filter-effect claim: only this test's explicit source changes.
    changed['/**']['ros__parameters']['preprocess']['self_filter_cylinders'] = [0.0, 0.0, 0.9]
    external_file(world, 'self_filter_changed.yaml', changed)
    rejected = cli(*command('first_trial/navigation', world), '--config', config, expected=1)
    assert 'groups of five' in rejected.stderr


def test_unknown_slot_rejected(world):
    external = external_file(world, 'whatever.yaml', source('point_lio_mid360.yaml'))
    config = make_config(world, {'evil': str(external)})
    result = cli(*command('first_trial/navigation', world), '--config', config, expected=1)
    assert 'unknown localization slot' in result.stderr


def test_declared_but_unused_slot_rejected(world):
    external = external_file(world, 'slam.yaml', source('slam_toolbox_lio_mapping.yaml'))
    config = make_config(world, {'slam_toolbox': str(external)})
    result = cli(*command('first_trial/navigation', world), '--config', config, expected=1)
    assert 'not used by this entry' in result.stderr


def test_mapping_slot_reaches_mapping_entry(world):
    document = source('slam_toolbox_lio_mapping.yaml')
    external = external_file(world, 'slam_ok.yaml', document)
    config = make_config(world, {'slam_toolbox': str(external)})
    result = cli(*command('first_trial/mapping', world), '--config', config)
    document = json.loads(result.stdout)
    assert document['plan']['processes']['slam']['nodes']['/slam_toolbox']['mode'] == 'mapping'


def test_missing_and_fifo_localization_source_rejected(world):
    config = make_config(world, {'point_lio': str(world / 'missing.yaml')})
    result = cli(*command('first_trial/navigation', world), '--config', config, expected=1)
    assert 'No such file' in result.stderr or 'missing.yaml' in result.stderr

    fifo = world / 'fifo.yaml'
    import os
    if not fifo.exists():
        os.mkfifo(fifo)
    config = make_config(world, {'point_lio': str(fifo)})
    result = cli(*command('first_trial/navigation', world), '--config', config, expected=1)
    assert 'not a regular file' in result.stderr


def test_v2_config_without_native_unchanged(world):
    result = cli(*command('first_trial/navigation', world),
                 '--config', ROOT / 'src/sentry_config/test/fixtures/tuning_v2.yaml')
    document = json.loads(result.stdout)
    assert not [key for key in document['plan']['inputs']
                if key.startswith('localization_explicit/')]


def test_standalone_rejects_localization_sources(world):
    external = external_file(world, 'point_lio.yaml', source('point_lio_mid360.yaml'))
    config = make_config(world, {'point_lio': str(external)})
    result = cli('plan', '--installed', '--entry', 'standalone_frame', '--config', config,
                 expected=1)
    assert 'standalone_frame does not accept native sources' in result.stderr
