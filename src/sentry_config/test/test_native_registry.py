"""Native values are configurable; structural identities and technical checks remain."""
import copy
from pathlib import Path
import sys

import pytest

PACKAGE = Path(__file__).parents[1]
ROOT = PACKAGE.parents[1]
sys.path.insert(0, str(PACKAGE))
from sentry_config import native_registry
from sentry_config.core import load_yaml

# Frozen pre-migration fragments independently pin the native input contract.
SOURCES = Path(__file__).parent / 'fixtures/nav2_v1'


def fragment(name):
    return load_yaml((SOURCES / (name + '.yaml')).read_text())


def set_param(document, node, parameter, value):
    current = document
    for part in node.split('/'):
        current = current[part]
    current = current['ros__parameters']
    parts = parameter.split('.')
    for part in parts[:-1]:
        current = current[part]
    current[parts[-1]] = value


def run(entry, external, factory, merged=None, derived=None):
    native_registry.validate_external(entry, external, factory,
                                      merged if merged is not None else next(iter(external.values())),
                                      derived)


def test_legal_tunable_values_pass():
    factory = {'common': fragment('common'), 'terrain': fragment('terrain')}
    external = copy.deepcopy(factory)
    set_param(external['common'], 'controller_server', 'FollowPath.temperature', 0.5)
    set_param(external['common'], 'controller_server', 'FollowPath.gamma', 0.0)
    set_param(external['common'], 'controller_server', 'FollowPath.ObstaclesCritic.repulsion_weight', 2.5)
    set_param(external['common'], 'local_costmap/local_costmap',
              'inflation_layer.cost_scaling_factor', 3.0)
    set_param(external['common'], 'local_costmap/local_costmap',
              'inflation_layer.inflation_radius', 0.6)
    set_param(external['terrain'], 'local_costmap/local_costmap',
              'intensity_voxel_layer.min_obstacle_intensity', 0.1)
    set_param(external['terrain'], 'global_costmap/global_costmap',
              'intensity_voxel_layer.terrain_map_ext.obstacle_max_range', 12.0)
    set_param(external['terrain'], 'terrain_analysis', 'scanVoxelSize', 0.08)
    set_param(external['terrain'], 'terrain_analysis', 'quantileZ', 0.0)
    set_param(external['terrain'], 'terrain_analysis_ext', 'upperBoundZ', 0.6)
    run('first_trial/navigation', external, factory)


def test_structural_changes_rejected():
    factory = {'common': fragment('common'), 'terrain': fragment('terrain'),
               'terrain_static': fragment('terrain_static')}
    cases = [
        ('common', 'controller_server', 'FollowPath.plugin', 'nav2_mppi_controller::Other'),
        ('common', 'controller_server', 'FollowPath.motion_model', 'DiffDrive'),
        ('common', 'controller_server', 'controller_plugins', ['OtherPath']),
        ('common', 'controller_server', 'FollowPath.critics', ['GoalCritic']),
        ('common', 'bt_navigator', 'default_nav_to_pose_bt_xml', '$(find-pkg-share x)/evil.xml'),
        ('common', 'bt_navigator', 'plugin_lib_names', ['nav2_back_up_action_bt_node']),
        ('common', 'local_costmap/local_costmap', 'robot_base_frame', 'base_link'),
        ('terrain', 'local_costmap/local_costmap', 'intensity_voxel_layer.enabled', False),
        ('terrain', 'local_costmap/local_costmap', 'intensity_voxel_layer.combination_method', 0),
        ('terrain', 'local_costmap/local_costmap', 'intensity_voxel_layer.terrain_map.topic',
         '/other_cloud'),
        ('terrain_static', 'local_costmap/local_costmap', 'plugins', ['inflation_layer']),
    ]
    for name, node, parameter, value in cases:
        external = copy.deepcopy(factory)
        set_param(external[name], node, parameter, value)
        with pytest.raises(ValueError, match='structural/entry-derived'):
            run('first_trial/navigation', external, factory)


def test_counts_and_ordinary_values_are_not_limited_by_the_old_registry():
    factory = {'common': fragment('common'), 'terrain': fragment('terrain')}
    external = copy.deepcopy(factory)
    set_param(external['common'], 'controller_server', 'FollowPath.iteration_count', 10)
    set_param(external['common'], 'controller_server', 'FollowPath.batch_size', 2500)
    set_param(external['terrain'], 'terrain_analysis', 'clearingDis', 9.0)
    run('first_trial/navigation', external, factory)
    run('production_sim', external, factory)


def test_supported_optional_parameter_absent_from_factory_is_accepted():
    factory = {'common': fragment('common')}
    assert 'retry_attempt_limit' not in factory['common']['controller_server']['ros__parameters']['FollowPath']
    external = copy.deepcopy(factory)
    set_param(external['common'], 'controller_server', 'FollowPath.retry_attempt_limit', 3)
    run('first_trial/navigation', external, factory)
    set_param(external['common'], 'controller_server', 'FollowPath.retry_attempt_limit', 3.0)
    with pytest.raises(ValueError, match='expected int'):
        run('first_trial/navigation', external, factory)


def test_numeric_contracts_rejected():
    factory = {'common': fragment('common'), 'terrain': fragment('terrain')}
    cases = [
        ('common', 'controller_server', 'FollowPath.temperature', 0.0),
        ('common', 'controller_server', 'FollowPath.temperature', -1.0),
        ('common', 'controller_server', 'FollowPath.temperature', float('nan')),
        ('common', 'controller_server', 'FollowPath.temperature', True),
        ('common', 'controller_server', 'FollowPath.gamma', -0.1),
        ('common', 'local_costmap/local_costmap', 'inflation_layer.cost_scaling_factor', 0.0),
        ('terrain', 'global_costmap/global_costmap',
         'intensity_voxel_layer.min_obstacle_intensity', -0.1),
        ('terrain', 'global_costmap/global_costmap',
         'intensity_voxel_layer.terrain_map_ext.obstacle_max_range', 0.0),
        ('terrain', 'terrain_analysis', 'scanVoxelSize', 0.0),
        ('terrain', 'terrain_analysis', 'scanVoxelSize', -0.1),
        ('terrain', 'terrain_analysis', 'decayTime', -1.0),
        ('terrain', 'terrain_analysis', 'quantileZ', -0.1),
        ('terrain', 'terrain_analysis', 'quantileZ', 1.1),
        ('terrain', 'terrain_analysis_ext', 'scanVoxelSize', 0.0),
    ]
    for name, node, parameter, value in cases:
        external = copy.deepcopy(factory)
        set_param(external[name], node, parameter, value)
        with pytest.raises(ValueError):
            run('first_trial/navigation', external, factory)


def test_inverted_thresholds_rejected_on_final_document():
    factory = {'terrain': fragment('terrain')}
    external = copy.deepcopy(factory)
    set_param(external['terrain'], 'terrain_analysis', 'minRelZ', 0.6)
    set_param(external['terrain'], 'terrain_analysis', 'maxRelZ', 0.5)
    with pytest.raises(ValueError, match='minRelZ'):
        run('first_trial/navigation', external, factory, merged=external['terrain'])
    external = copy.deepcopy(factory)
    set_param(external['terrain'], 'local_costmap/local_costmap',
              'intensity_voxel_layer.min_obstacle_intensity', 0.9)
    with pytest.raises(ValueError, match='min_obstacle_intensity'):
        run('first_trial/navigation', external, factory, merged=external['terrain'])


def test_derived_conflict_rejected_same_value_accepted():
    factory = {'common': fragment('common'), 'terrain_static': fragment('terrain_static')}
    derived = {('local_costmap/local_costmap', 'robot_radius'): 0.42,
               ('controller_server', 'use_sim_time'): False}
    external = copy.deepcopy(factory)
    set_param(external['common'], 'local_costmap/local_costmap', 'robot_radius', 0.42)
    run('first_trial/navigation', external, factory, derived=derived)
    conflicting = copy.deepcopy(factory)
    set_param(conflicting['common'], 'local_costmap/local_costmap', 'robot_radius', 0.5)
    with pytest.raises(ValueError, match='derived'):
        run('first_trial/navigation', conflicting, factory, derived=derived)
    conflicting = copy.deepcopy(factory)
    set_param(conflicting['terrain_static'], 'controller_server', 'use_sim_time', True)
    with pytest.raises(ValueError, match='derived'):
        run('first_trial/navigation', conflicting, factory, derived=derived)


def test_native_speed_values_are_data_not_an_extra_approval_policy():
    factory = {'common': fragment('common')}
    derived = {('controller_server', 'FollowPath.vx_max'): 0.35}
    external = copy.deepcopy(factory)
    set_param(external['common'], 'controller_server', 'FollowPath.vx_max', 0.9)
    # The final profile may explicitly override this native source. That
    # precedence must be visible in the plan, not enforced as a hidden ceiling.
    run('first_trial/navigation', external, factory, derived=derived)
    run('simulation', external, factory, derived=derived)


def test_fragment_completeness_enforced():
    factory = {'common': fragment('common')}
    external = copy.deepcopy(factory)
    del external['common']['controller_server']['ros__parameters']['FollowPath']['temperature']
    with pytest.raises(ValueError, match='missing'):
        run('first_trial/navigation', external, factory)
    added = copy.deepcopy(factory)
    added['common']['controller_server']['ros__parameters']['FollowPath']['unknown_knob'] = 1
    with pytest.raises(ValueError, match='unknown parameter'):
        run('first_trial/navigation', added, factory)
    unknown = copy.deepcopy(factory)
    with pytest.raises(ValueError, match='unknown fragment'):
        run('first_trial/navigation', {'no_such': unknown['common']}, factory)


def test_type_contracts_do_not_act_as_entry_permissions():
    factory = {'common': fragment('common')}
    external = copy.deepcopy(factory)
    set_param(external['common'], 'controller_server', 'FollowPath.temperature', 0.5)
    # Whether this source has an active consumer is checked by the entry compiler.
    run('first_trial/mapping', external, factory)
    terrain = {'terrain': fragment('terrain')}
    terrain_external = copy.deepcopy(terrain)
    set_param(terrain_external['terrain'], 'terrain_analysis', 'scanVoxelSize', 0.08)
    run('first_trial/mapping', terrain_external, terrain)


def test_registry_metadata_complete():
    for (node, parameter), rule in native_registry.REGISTRY.items():
        assert rule['category'] in ('tunable', 'derived'), (node, parameter)
        assert rule['entries'], (node, parameter)
        assert rule['role'], (node, parameter)
        if rule['category'] == 'tunable':
            assert rule['check'] is not None, (node, parameter)
        else:
            assert rule['check'] is None, (node, parameter)
