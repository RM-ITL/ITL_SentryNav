"""P3b: explicit native Nav2 fragments through the installed compiler; no ROS graph."""
import json
from pathlib import Path
import subprocess
import sys

import pytest
import yaml

ROOT = Path(__file__).parents[3]
SOURCES = ROOT / 'src/sentry_config/test/fixtures/nav2_v1'


def cli(*args, expected=0):
    command = [sys.executable, '-B', str(ROOT / 'scripts/params.py')]
    result = subprocess.run(command + list(map(str, args)), text=True,
                            capture_output=True, timeout=90)
    assert result.returncode == expected, (args, result.stdout, result.stderr)
    return result


def fragment(name):
    return yaml.safe_load((SOURCES / (name + '.yaml')).read_text())


def make_config(tmp_path, sources):
    document = yaml.safe_load((ROOT / 'src/sentry_config/test/fixtures/tuning_v2.yaml').read_text())
    document['schema_version'] = 3
    document['native'] = {'nav2_sources': sources}
    path = tmp_path / 'native.yaml'
    path.write_text(yaml.safe_dump(document, sort_keys=False))
    return path


def native_config(tmp_path, name, mutate, fragment_name='common'):
    document = fragment(fragment_name)
    mutate(document)
    external = tmp_path / (name + '.yaml')
    external.write_text(yaml.safe_dump(document, sort_keys=False))
    return make_config(tmp_path, {fragment_name: str(external)})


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


def test_legal_tunable_reaches_plan_and_bundle(world):
    def mutate(document):
        document['controller_server']['ros__parameters']['FollowPath']['temperature'] = 0.5
    config = native_config(world, 'common_temperature', mutate)
    result = cli(*command('first_trial/navigation', world), '--config', config,
                 '--output', world / 'bundle')
    document = json.loads(result.stdout)
    node = document['plan']['processes']['controller']['nodes']['/controller_server']
    assert node['FollowPath.temperature'] == 0.5
    trace = document['plan']['processes']['controller']['provenance']['/controller_server'][
        'FollowPath.temperature']
    assert trace['history'][-1]['file'] == 'common.yaml'
    assert trace['history'][-1]['value'] == 0.5
    explicit_inputs = [key for key in document['plan']['inputs'] if key.startswith('nav2_explicit/')]
    assert explicit_inputs == ['nav2_explicit/common.yaml']
    assert len(document['plan']['inputs'][explicit_inputs[0]]['sha256']) == 64
    # Other protected values still come from the factory snapshot.
    assert node['FollowPath.plugin'] == 'nav2_mppi_controller::MPPIController'
    materialized = yaml.safe_load((world / 'bundle/parameters/controller.yaml').read_text())
    assert materialized['/controller_server']['ros__parameters']['FollowPath.temperature'] == 0.5


def test_terrain_tunable_reaches_mapping_entry(world):
    def mutate(document):
        document['terrain_analysis']['ros__parameters']['scanVoxelSize'] = 0.08
    config = native_config(world, 'terrain_voxel', mutate, fragment_name='terrain')
    result = cli(*command('first_trial/mapping', world), '--config', config)
    document = json.loads(result.stdout)
    node = document['plan']['processes']['terrain']['nodes']['/terrain_analysis']
    assert node['scanVoxelSize'] == 0.08


def test_protected_and_derived_changes_rejected(world):
    def plugin(document):
        document['controller_server']['ros__parameters']['FollowPath']['plugin'] = \
            'nav2_mppi_controller::EvilController'
    config = native_config(world, 'bad_plugin', plugin)
    result = cli(*command('first_trial/navigation', world), '--config', config, expected=1)
    assert 'structural/entry-derived value conflict' in result.stderr and 'FollowPath.plugin' in result.stderr

    def radius(document):
        for costmap in ('local_costmap', 'global_costmap'):
            document[costmap][costmap]['ros__parameters']['robot_radius'] = 0.5
    config = native_config(world, 'bad_radius', radius)
    result = cli(*command('first_trial/navigation', world), '--config', config, expected=1)
    assert 'derived' in result.stderr and 'robot_radius' in result.stderr

    def bt(document):
        document['bt_navigator']['ros__parameters']['default_nav_to_pose_bt_xml'] = \
            '$(find-pkg-share sisyphus_nav)/behavior_trees/evil.xml'
    config = native_config(world, 'bad_bt', bt)
    result = cli(*command('first_trial/navigation', world), '--config', config, expected=1)
    assert 'structural/entry-derived value conflict' in result.stderr
    assert 'default_nav_to_pose_bt_xml' in result.stderr


def test_fragment_shape_errors_rejected(world):
    def dropped(document):
        del document['controller_server']['ros__parameters']['FollowPath']['temperature']
    config = native_config(world, 'dropped', dropped)
    result = cli(*command('first_trial/navigation', world), '--config', config, expected=1)
    assert 'missing' in result.stderr and 'temperature' in result.stderr

    def added(document):
        document['controller_server']['ros__parameters']['FollowPath']['extra_knob'] = 1
    config = native_config(world, 'added', added)
    result = cli(*command('first_trial/navigation', world), '--config', config, expected=1)
    assert 'unknown parameter' in result.stderr

    def inverted(document):
        document['terrain_analysis']['ros__parameters']['minRelZ'] = 0.6
        document['terrain_analysis']['ros__parameters']['maxRelZ'] = 0.5
    config = native_config(world, 'inverted', inverted, fragment_name='terrain')
    result = cli(*command('first_trial/navigation', world), '--config', config, expected=1)
    assert 'minRelZ' in result.stderr

    def unknown_fragment_name(tmp_path=world):
        return make_config(tmp_path, {'evil': '/tmp/whatever.yaml'})
    config = unknown_fragment_name()
    result = cli(*command('first_trial/navigation', world), '--config', config, expected=1)
    assert 'unknown Nav2 fragment' in result.stderr


def test_missing_and_fifo_explicit_fragment_rejected(world):
    config = make_config(world, {'common': str(world / 'missing.yaml')})
    result = cli(*command('first_trial/navigation', world), '--config', config, expected=1)
    assert 'No such file' in result.stderr or 'missing.yaml' in result.stderr

    fifo = world / 'fifo.yaml'
    import os
    if not fifo.exists():
        os.mkfifo(fifo)
    config = make_config(world, {'common': str(fifo)})
    result = cli(*command('first_trial/navigation', world), '--config', config, expected=1)
    assert 'not a regular file' in result.stderr


def test_v2_config_without_native_unchanged(world):
    result = cli(*command('first_trial/navigation', world),
                 '--config', ROOT / 'src/sentry_config/test/fixtures/tuning_v2.yaml')
    document = json.loads(result.stdout)
    assert not [key for key in document['plan']['inputs'] if key.startswith('nav2_explicit/')]


def test_standalone_rejects_native_sources(world):
    def mutate(document):
        document['controller_server']['ros__parameters']['FollowPath']['temperature'] = 0.5
    config = native_config(world, 'standalone_native', mutate)
    result = cli('plan', '--installed', '--entry', 'standalone_frame', '--config', config,
                 expected=1)
    assert 'standalone_frame does not accept native sources' in result.stderr
