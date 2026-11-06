"""Consumer representation and indexing rules, independent of trial work points."""
from pathlib import Path
import sys

import pytest

sys.path.insert(0, str(Path(__file__).parents[1]))
from sentry_config import native_contracts, native_localization, layout


@pytest.mark.parametrize('node,name,value', [
    ('point_lio', 'mapping.plane_thr', 1e100),
    ('point_lio', 'mapping.det_range', 1e100),
    ('point_lio', 'mapping.ivox_grid_resolution', 1e-40),
    ('point_lio', 'filter_size_surf', 1e-40),
    ('point_lio', 'filter_size_map', 1e100),
    ('terrain_analysis', 'scanVoxelSize', 1e100),
    ('terrain_analysis_ext', 'scanVoxelSize', 1e-40),
    ('controller_server', 'FollowPath.GoalCritic.cost_weight', 1e100),
    ('controller_server', 'FollowPath.ObstaclesCritic.collision_cost', 1e100),
])
def test_downstream_float_fields_and_voxel_reciprocals_are_representable(node, name, value):
    with pytest.raises(ValueError, match='float32'):
        native_contracts.validate(node, name, value, {name: .1})


@pytest.mark.parametrize('value', [.001, .6, 1.2, 10.0])
@pytest.mark.parametrize('node,name', [('point_lio', 'filter_size_map'),
                                      ('terrain_analysis', 'scanVoxelSize')])
def test_voxels_have_no_trial_or_performance_ceiling(node, name, value):
    native_contracts.validate(node, name, value, {name: .1})


@pytest.mark.parametrize('name,value', [('preprocess.scan_line', 129),
                                      ('ivox_nearby_type', 7)])
def test_lio_fixed_buffer_and_neighbour_mode_cannot_silently_overflow_or_fallback(name, value):
    with pytest.raises(ValueError, match='128|ivox_nearby_type'):
        native_contracts.validate('point_lio', name, value, {name: 6})


def test_lio_real_supported_boundaries_remain_usable():
    native_contracts.validate('point_lio', 'preprocess.scan_line', 128,
                              {'preprocess.scan_line': 6})
    for value in (0, 6, 18, 26):
        native_contracts.validate('point_lio', 'ivox_nearby_type', value,
                                  {'ivox_nearby_type': 18})


@pytest.mark.parametrize('name,value', [
    ('preprocess.self_filter_boxes', [1., 0., 0., 0., 1., 1.]),
    ('preprocess.self_filter_cylinders', [0., 0., -.5, 0., 1.]),
    ('preprocess.self_filter_cylinders', [0., 0., .5, 1., 0.]),
])
def test_filter_shape_validity_is_checked_before_node_start(name, value):
    with pytest.raises(ValueError, match='box|cylinder'):
        native_contracts.validate('point_lio', name, value, {name: []})


@pytest.mark.parametrize('lower,upper,minimum,maximum', [
    ('min_height', 'max_height', 2., 1.),
    ('min_intensity', 'max_intensity', .9, .1),
    ('range_min', 'range_max', 5., 1.),
    ('angle_min', 'angle_max', 1., -1.),
])
def test_projection_cross_field_order_is_not_only_a_type_check(lower, upper, minimum, maximum):
    values = {lower: minimum, upper: maximum}
    document = {'mapping_pointcloud_to_laserscan': values}
    with pytest.raises(ValueError, match=lower):
        native_localization.validate_external('first_trial/mapping', 'mapping_projection',
                                              document, document)


@pytest.mark.parametrize('rate', [1e100, 1e-100])
def test_simulation_executor_period_must_exist_in_rcl_timer_representation(rate):
    with pytest.raises(ValueError, match='int64 nanoseconds'):
        layout.validate_runtime_parameters('sim_executor',
            dict(joint_timeout_s=.5, max_accel=0., publish_rate_hz=rate))


@pytest.mark.parametrize('span', ['1e100', '1e-100'])
def test_simulated_point_time_cannot_overflow_or_select_the_zero_time_fallback(span):
    source = Path(__file__).parents[3] / 'config/profiles/simulation_runtime.yaml'
    raw = source.read_bytes().replace(b'"0.000001"', ('"' + span + '"').encode())
    with pytest.raises(ValueError, match='float32'):
        layout.simulation_runtime_bytes(raw)


@pytest.mark.parametrize('rate', [.1, 200.])
def test_livox_service_value_cannot_disguise_the_drivers_clamped_frequency(rate):
    values = layout.component_defaults(Path(__file__).parents[3] / 'config')['livox']
    values['publish_freq'] = rate
    with pytest.raises(ValueError, match='silent clamp'):
        layout.validate_component('livox', values)
