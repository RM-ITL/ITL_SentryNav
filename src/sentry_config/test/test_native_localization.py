"""Native localization: cold-start values, structural ownership and input validity."""
import copy
from pathlib import Path
import sys

import pytest

PACKAGE = Path(__file__).parents[1]
ROOT = PACKAGE.parents[1]
sys.path.insert(0, str(PACKAGE))
from sentry_config import native_localization
from sentry_config.ros_yaml import parse

from sentry_config.layout import source_asset


def parsed(name):
    return parse(source_asset(ROOT, 'sentry_localization', 'config/' + name).read_text())


def lio():
    return parsed('point_lio_mid360.yaml')


def run(entry, slot, external, factory):
    native_localization.validate_external(entry, slot, external, factory)


def test_legal_lio_tunables_pass():
    factory = lio()
    external = copy.deepcopy(factory)
    external['/**']['filter_size_surf'] = 0.3
    external['/**']['filter_size_map'] = 0.2
    external['/**']['preprocess.blind'] = 0.3
    run('first_trial/navigation', 'point_lio', external, factory)
    run('first_trial/mapping', 'point_lio', external, factory)
    run('simulation', 'point_lio', external, factory)


def test_lio_types_and_structural_ownership_are_still_checked():
    factory = lio()
    cases = [('common.lid_topic', '/other/cloud'), ('common.imu_topic', '/other/imu'),
             ('preprocess.lidar_type', 123), ('preprocess.mid360_tag_filter', 'unsupported'),
             ('mapping.satu_acc', '3.0'), ('mapping.extrinsic_T', 123),
             ('use_imu_as_input', 123), ('publish.tf_send_en', True), ('mapping.gravity', [0.0])]
    for parameter, value in cases:
        external = copy.deepcopy(factory)
        external['/**'][parameter] = value
        with pytest.raises(ValueError):
            run('first_trial/navigation', 'point_lio', external, factory)


def test_known_lio_values_beyond_the_old_three_key_allowlist():
    factory = lio()
    external = copy.deepcopy(factory)
    external['/**'].update({
        'point_filter_num': 3,
        'mapping.satu_acc': 4.0,
        'mapping.extrinsic_T': [0.01, 0.02, 0.03],
        'mapping.gravity': [0.0, 0.0, -9.81],
        'mapping.initialize_gyro_bias': True,
    })
    for entry in ('first_trial/navigation', 'first_trial/mapping', 'production_sim'):
        run(entry, 'point_lio', external, factory)


def test_lio_numeric_contracts_rejected():
    factory = lio()
    cases = [('filter_size_surf', 0.0), ('filter_size_surf', -0.5),
             ('filter_size_surf', float('nan')), ('filter_size_surf', True),
             ('filter_size_map', 0.0), ('filter_size_map', -1.0),
             ('preprocess.blind', -0.1)]
    for parameter, value in cases:
        external = copy.deepcopy(factory)
        external['/**'][parameter] = value
        with pytest.raises(ValueError):
            run('first_trial/navigation', 'point_lio', external, factory)


def test_lio_completeness_enforced():
    factory = lio()
    dropped = copy.deepcopy(factory)
    del dropped['/**']['preprocess.blind']
    with pytest.raises(ValueError, match='missing'):
        run('first_trial/navigation', 'point_lio', dropped, factory)
    added = copy.deepcopy(factory)
    added['/**']['evil_knob'] = 1
    with pytest.raises(ValueError, match='unknown parameter'):
        run('first_trial/navigation', 'point_lio', added, factory)


def test_type_contract_is_not_a_standalone_entry_permission_check():
    factory = lio()
    external = copy.deepcopy(factory)
    external['/**']['filter_size_surf'] = 0.3
    # The complete standalone entry rejects unused native sources before launch;
    # this validator only checks the declared component's values.
    run('standalone_frame', 'point_lio', external, factory)


def test_unknown_slot_rejected():
    with pytest.raises(ValueError, match='unknown localization slot'):
        run('first_trial/navigation', 'nope', {'/**': {'a': 1.0}}, {'/**': {'a': 1.0}})


def test_selector_mismatch_rejected():
    factory = lio()
    external = {'/point_lio': dict(factory['/**'])}
    with pytest.raises(ValueError, match='selector'):
        run('first_trial/navigation', 'point_lio', external, factory)


def test_self_filter_dimensions_are_configurable_but_shape_must_be_valid():
    factory = parsed('self_filter_chassis_520_near.yaml')
    run('first_trial/navigation', 'self_filter', copy.deepcopy(factory), factory)
    changed = copy.deepcopy(factory)
    changed['/**']['preprocess.self_filter_cylinders'] = [0.0, 0.0, 0.9, 0.31, 0.52]
    run('first_trial/navigation', 'self_filter', changed, factory)
    changed['/**']['preprocess.self_filter_cylinders'].pop()
    with pytest.raises(ValueError, match='groups of five'):
        run('first_trial/navigation', 'self_filter', changed, factory)


@pytest.mark.parametrize('name,slot,parameter,value', [
    ('slam_toolbox_lio_mapping.yaml', 'slam_toolbox', 'minimum_time_interval', .4),
    ('mapping_projection.yaml', 'mapping_projection', 'max_height', .9),
])
def test_mapping_numeric_values_need_not_equal_factory(name, slot, parameter, value):
    factory = parsed(name)
    changed = copy.deepcopy(factory)
    parameters = next(iter(changed.values()))
    assert parameter in parameters
    parameters[parameter] = value
    run('first_trial/mapping', slot, changed, factory)


def test_mapping_does_not_steal_transform_ownership():
    factory = parsed('slam_toolbox_lio_mapping.yaml')
    changed = copy.deepcopy(factory)
    next(iter(changed.values()))['transform_publish_period'] = .1
    with pytest.raises(ValueError, match='structural'):
        run('first_trial/mapping', 'slam_toolbox', changed, factory)


def test_registry_metadata_complete():
    for (slot, parameter), rule in native_localization.REGISTRY.items():
        assert slot in native_localization.SLOTS, (slot, parameter)
        assert rule['category'] == 'tunable', (slot, parameter)
        assert rule['entries'], (slot, parameter)
        assert rule['role'] == native_localization.SLOTS[slot], (slot, parameter)
        assert rule['check'] is not None, (slot, parameter)
