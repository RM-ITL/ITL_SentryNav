"""Functional root config is the only maintenance source; migration is typed-equivalent."""
import copy
import json
import os
from pathlib import Path
import shutil
import sys

import pytest
import yaml

PACKAGE = Path(__file__).parents[1]
ROOT = PACKAGE.parents[1]
sys.path.insert(0, str(PACKAGE))
from sentry_config.core import ConfigRepository, load_yaml, typed_equal
from sentry_config.data import TuningSource, configuration_info
from sentry_config.layout import component_defaults, load_layout, source_asset
from sentry_config import nav2gen
from sentry_config.plan import InputSnapshot

FIXTURES = Path(__file__).parent / 'fixtures'


@pytest.fixture
def config(tmp_path):
    root = tmp_path / 'config'
    shutil.copytree(ROOT / 'config', root)
    return root


def change(path, action):
    document = yaml.safe_load(path.read_text())
    action(document)
    path.write_text(yaml.safe_dump(document, sort_keys=False))


def test_manifest_has_no_duplicate_numeric_maintenance_source():
    entry = load_yaml((ROOT / 'config/tuning.yaml').read_text())
    assert entry['schema_version'] == 5
    assert entry['resources'] == 'resources.yaml'
    assert entry['application'] == 'profiles/application.yaml'
    assert all(isinstance(p, str) for p in entry['defaults'])
    assert all(isinstance(p, str) for p in entry['profiles'].values())
    repo = ConfigRepository(ROOT / 'config')
    baseline = json.loads((FIXTURES / 'profiles_before_tuning_v2.json').read_text())
    for name, expected in baseline.items():
        current = repo.resolve(name)
        assert typed_equal(current.values, expected)
        for key in current.values:
            doc = current.explain(key)['documentation']
            assert doc['file'] != 'tuning.yaml'
            assert doc['excerpt'] and doc['line'] > 0
            assert (ROOT / 'config' / doc['file']).read_text().splitlines()[doc['line'] - 1] == doc['yaml_line']


def test_modular_change_reaches_all_shared_consumers(config):
    change(config / 'control/execution.yaml', lambda d: d['execution'].update(command_timeout_s=.15))
    repo = ConfigRepository(config)
    for role in ('adapter', 'gate', 'bridge'):
        assert repo.resolve('first_trial').node_parameters(role)['cmd_vel_timeout_s'] == .15
    assert repo.resolve('standalone_frame').values['execution.command_timeout_s'] == .5
    explanation = repo.resolve('first_trial').explain('execution.command_timeout_s')
    assert explanation['history'][-1]['file'] == 'control/execution.yaml'


@pytest.mark.parametrize('reference', ['../outside.yaml', '/absolute.yaml', './control/execution.yaml',
                                        'control//execution.yaml', 'tuning.yaml', 'control/x.txt', True])
def test_invalid_source_references_rejected(config, reference):
    change(config / 'tuning.yaml', lambda d: d['defaults'].__setitem__(0, reference))
    with pytest.raises(ValueError):
        ConfigRepository(config)


def test_duplicate_source_and_duplicate_value_owner_rejected(config):
    change(config / 'tuning.yaml', lambda d: d['defaults'].append(d['defaults'][0]))
    with pytest.raises(ValueError, match='unique'):
        ConfigRepository(config)
    change(config / 'tuning.yaml', lambda d: d['defaults'].__setitem__(-1, 'control/duplicate.yaml'))
    shutil.copy2(config / 'control/execution.yaml', config / 'control/duplicate.yaml')
    with pytest.raises(ValueError, match='duplicate default owner'):
        ConfigRepository(config)


@pytest.mark.parametrize('kind', ['missing', 'directory', 'fifo', 'oversized'])
def test_modular_source_is_bounded_regular_file(config, kind):
    path = config / 'control/execution.yaml'
    path.unlink()
    if kind == 'directory':
        path.mkdir()
    elif kind == 'fifo':
        os.mkfifo(path)
    elif kind == 'oversized':
        path.write_bytes(b' ' * (1024 * 1024 + 1))
    with pytest.raises((OSError, ValueError)):
        ConfigRepository(config)
    with pytest.raises(ValueError, match='no fallback'):
        TuningSource(config_file=config / 'tuning.yaml')


def test_unlisted_files_do_not_become_sources(config):
    (config / 'modules').mkdir()
    (config / 'modules/execution.yaml').write_text('invalid: [')
    (config / 'profiles/unlisted.yaml').write_text('invalid: [')
    assert ConfigRepository(config).resolve().values['execution.command_timeout_s'] == .2


def test_v5_validates_selected_profile_chain_without_requiring_unselected_profiles(config):
    change(config / 'profiles/production_sim.yaml', lambda d: d.update(extends='missing'))
    source = TuningSource(config_file=config / 'tuning.yaml')
    assert source.resolve('first_trial').values['execution.command_timeout_s'] == .2
    with pytest.raises(ValueError, match='unknown profile'):
        source.resolve('production_sim')


def test_v4_keeps_its_eager_explicit_reference_boundary(config):
    def old_format(document):
        document.update(schema_version=4)
        document.pop('resources')
        document.pop('application')
    change(config / 'tuning.yaml', old_format)
    change(config / 'profiles/production_sim.yaml', lambda d: d.update(extends='missing'))
    with pytest.raises(ValueError, match='unknown profile'):
        TuningSource(config_file=config / 'tuning.yaml')


def test_external_modular_snapshot_freezes_each_file(config):
    source = TuningSource(config_file=config / 'tuning.yaml')
    before = source.resolve('first_trial').report()
    identities = source.snapshot.report()
    assert len(identities) == 10  # entry + seven defaults + selected first_trial/competition chain
    assert 'explicit_tuning_source/control/execution.yaml' in identities
    assert 'explicit_tuning_source/profiles/production_sim.yaml' not in identities
    assert 'explicit_tuning_source/profiles/standalone_frame.yaml' not in identities
    assert configuration_info(dict(mode='installed', inputs=identities))['config_origin'] == 'explicit_file'
    change(config / 'control/execution.yaml', lambda d: d['execution'].update(command_timeout_s=.12))
    assert source.resolve('first_trial').report() == before
    with pytest.raises(ValueError, match='changed'):
        source.snapshot.verify()
    assert TuningSource(config_file=config / 'tuning.yaml').resolve('first_trial').values['execution.command_timeout_s'] == .12


def test_modular_symlink_target_is_bound(config):
    path = config / 'control/execution.yaml'
    saved = path.with_name('execution-saved.yaml')
    path.rename(saved)
    path.symlink_to(saved.name)
    source = TuningSource(config_file=config / 'tuning.yaml')
    other = path.with_name('execution-other.yaml')
    shutil.copy2(saved, other)
    path.unlink()
    path.symlink_to(other.name)
    with pytest.raises(ValueError, match='changed'):
        source.snapshot.verify()


def test_all_owned_assets_have_one_root_source():
    layout = load_layout(ROOT / 'config')
    for target, relative in layout['assets'].items():
        package, asset = target.split('/', 1)
        assert source_asset(ROOT, package, asset) == ROOT / 'config' / relative
        assert (ROOT / 'config' / relative).is_file()
        assert not (ROOT / 'src' / target).exists()


def test_six_logical_fragments_equal_independent_pre_migration_bytes():
    snapshot = InputSnapshot()
    nav2gen.freeze_fragments(snapshot, ROOT / 'config')
    for fragment in nav2gen.FRAGMENTS:
        current = load_yaml(snapshot.payload(nav2gen.source_identifier(fragment)).decode())
        before = load_yaml((FIXTURES / 'nav2_v1' / (fragment + '.yaml')).read_text())
        assert typed_equal(current, before)
    result = nav2gen.compose(snapshot, 'terrain_static',
                            sources={f: nav2gen.source_identifier(f) for f in nav2gen.FRAGMENTS}, identity='test')
    origin = result.histories['controller_server.ros__parameters.FollowPath.temperature'][-1]['maintenance_source']
    assert origin['file'] == 'config/control/controller.yaml'
    assert origin['line'] > 0 and origin['excerpt']


def test_fragment_manifest_duplicate_and_missing_owner_rejected(config):
    change(config / 'resources.yaml', lambda d: d['nav2_fragments']['common'].append('control/controller.yaml'))
    with pytest.raises(ValueError, match='Duplicated'):
        nav2gen.freeze_fragments(InputSnapshot(), config)
    change(config / 'resources.yaml', lambda d: d['nav2_fragments']['common'].__setitem__(-1, 'control/duplicate.yaml'))
    shutil.copy2(config / 'control/controller.yaml', config / 'control/duplicate.yaml')
    with pytest.raises(ValueError, match='Duplicate Nav2 maintenance owner'):
        nav2gen.freeze_fragments(InputSnapshot(), config)


def test_components_have_explicit_configuration_and_frozen_inputs(config):
    snapshot = InputSnapshot()
    defaults = component_defaults(config, snapshot)
    assert defaults['sensor']['max_measurement_age_s'] == .5
    assert defaults['livox']['publish_freq'] == 10.0
    assert defaults['pose']['lio_timeout_s'] == .5
    change(config / 'sensors/pipeline.yaml', lambda d: d['/**']['ros__parameters'].update(max_measurement_age_s=.6))
    assert defaults['sensor']['max_measurement_age_s'] == .5
    with pytest.raises(ValueError, match='changed'):
        snapshot.verify()
    assert component_defaults(config)['sensor']['max_measurement_age_s'] == .6


@pytest.mark.parametrize('relative,mutate', [
    ('sensors/pipeline.yaml', lambda d: d['/**']['ros__parameters'].pop('max_measurement_age_s')),
    ('sensors/pipeline.yaml', lambda d: d['/**']['ros__parameters'].update(unknown=1.0)),
    ('sensors/pipeline.yaml', lambda d: d['/**']['ros__parameters'].update(min_cloud_hz=11.0)),
    ('sensors/livox_driver.yaml', lambda d: d['/**']['ros__parameters'].update(publish_freq=0.0)),
    ('localization/pose_adapter.yaml', lambda d: d['/**']['ros__parameters'].update(lio_timeout_s=True)),
])
def test_component_sources_require_complete_typed_contract(config, relative, mutate):
    change(config / relative, mutate)
    with pytest.raises(ValueError):
        component_defaults(config)


@pytest.mark.parametrize('relative,mutate', [
    ('localization/mapping/scan_gate.yaml', lambda d: d['/mapping_scan_gate']['ros__parameters'].update(min_valid_ranges=True)),
    ('control/simulation/executor.yaml', lambda d: d['/sim_chassis_executor']['ros__parameters'].update(publish_rate_hz=0.0)),
    ('robot/simulation/body_profiles.yaml', lambda d: d['nominal_520'].update(x=-0.52)),
    ('profiles/simulation_runtime.yaml', lambda d: d.update(point_time_span_s='nan')),
])
def test_supplementary_runtime_config_is_validated(config, relative, mutate):
    from sentry_config.layout import check_runtime_sources
    check_runtime_sources(config)
    change(config / relative, mutate)
    with pytest.raises(ValueError):
        check_runtime_sources(config)


def test_missing_registered_asset_cannot_reactivate_old_package_copy(config):
    target = 'sentry_localization/config/point_lio_mid360.yaml'
    old = config.parent / 'src' / target
    old.parent.mkdir(parents=True)
    shutil.copy2(config / 'localization/point_lio_mid360.yaml', old)
    change(config / 'resources.yaml', lambda d: d['assets'].pop(target))
    with pytest.raises(ValueError, match='coverage'):
        source_asset(config.parent, 'sentry_localization', 'config/point_lio_mid360.yaml')


def test_factory_v5_check_requires_resource_manifest(config):
    from sentry_config.cli import check
    (config / 'resources.yaml').unlink()
    with pytest.raises(FileNotFoundError):
        check(config.parent)


def test_lio_simulation_is_only_differences_and_matches_independent_fixture(config):
    from sentry_config import localizationgen
    common = config / 'localization/point_lio_mid360.yaml'
    differences = config / 'profiles/localization/point_lio_simulation.yaml'
    expected = load_yaml((FIXTURES / 'point_lio_simulation_v1.yaml').read_text())
    assert typed_equal(localizationgen.compose(common.read_bytes(), differences.read_bytes()), expected)
    assert not (config / 'localization/point_lio_mid360_simulation.yaml').exists()
    change(common, lambda d: d['/**']['ros__parameters'].update(filter_size_surf=.3))
    composed = localizationgen.compose(common.read_bytes(), differences.read_bytes())
    assert composed['/**']['ros__parameters']['filter_size_surf'] == .3
    assert composed['/**']['ros__parameters']['mapping']['acc_norm'] == 9.81
    change(differences, lambda d: d['/**']['ros__parameters'].update(filter_size_surf=.4))
    with pytest.raises(ValueError, match='coverage'):
        localizationgen.compose(common.read_bytes(), differences.read_bytes())
