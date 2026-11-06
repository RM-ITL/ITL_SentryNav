"""MPPI 1.1.20 input representation/relationships, not trial operating limits."""
import math
from pathlib import Path
import struct
import sys

import pytest

sys.path.insert(0, str(Path(__file__).parents[1]))
from sentry_config import native_contracts, native_registry

PLUGIN = 'nav2_mppi_controller::MPPIController'
FLOAT32_MAX = float.fromhex('0x1.fffffep+127')
FLOAT32_MIN = float.fromhex('0x1p-149')
OPTIMIZER_FLOATS = ('model_dt', 'temperature', 'gamma', 'vx_max', 'vx_min',
                    'vy_max', 'wz_max', 'vx_std', 'vy_std', 'wz_std')


def controller(frequency=30.0, model_dt=.05, time_steps=40, **extra):
    return {'controller_server': {'ros__parameters': {
        'controller_frequency': frequency,
        'FollowPath': dict(plugin=PLUGIN, model_dt=model_dt, time_steps=time_steps,
                           temperature=.3, gamma=.015, **extra)}}}


def check(document):
    native_registry.validate_combinations(document, 'test MPPI document')


@pytest.mark.parametrize('frequency,dt,steps', [
    (30.0, .05, 1),  # shift OFF; short sequences skip filtering, no arbitrary 20/21 floor
    (20.0, .05, 2), (30.0, 1/30, 2), (100.0, .01, 2),
    (200.0, .005, 2), (10.0, .1, 2),
    (30.0, 1/30 - .5e-6, 2),  # upstream epsilon admits this slightly smaller dt
])
def test_legal_periods_and_short_sequences_remain_configurable(frequency, dt, steps):
    check(controller(frequency, dt, steps))


@pytest.mark.parametrize('frequency,dt', [(30.0, .01), (10.0, .05), (30.0, 1/30 - 2e-6)])
def test_model_period_must_satisfy_actual_optimizer_relation(frequency, dt):
    with pytest.raises(ValueError, match='controller_frequency.*model_dt|model_dt.*controller_frequency'):
        check(controller(frequency, dt))


@pytest.mark.parametrize('frequency,dt', [(20.0, .05), (30.0, 1/30), (100.0, .01)])
def test_shift_requires_offset_one_and_penultimate_element(frequency, dt):
    with pytest.raises(ValueError, match='time_steps.*shift'):
        check(controller(frequency, dt, 1))


@pytest.mark.parametrize('frequency', [0.0, -1.0, float('nan'), float('inf'),
                                        30, True, 1e100, 1e-100])
def test_frequency_has_its_real_double_and_nanosecond_period_contract(frequency):
    with pytest.raises(ValueError, match='controller_frequency'):
        check(controller(frequency))


@pytest.mark.parametrize('steps', [0, -1, True, 1.0, 2**31])
def test_horizon_uses_positive_intermediate_cpp_int(steps):
    with pytest.raises(ValueError, match='time_steps'):
        check(controller(time_steps=steps))


@pytest.mark.parametrize('parameter', OPTIMIZER_FLOATS)
@pytest.mark.parametrize('value', [1e100, -1e100, math.nextafter(FLOAT32_MAX, math.inf)])
def test_optimizer_float_storage_cannot_overflow(parameter, value):
    name = 'FollowPath.' + parameter
    with pytest.raises(ValueError, match='float32'):
        native_contracts.validate('controller_server', name, value, {name: .3})


@pytest.mark.parametrize('parameter', OPTIMIZER_FLOATS)
def test_nonzero_optimizer_input_cannot_silently_underflow_to_zero(parameter):
    name = 'FollowPath.' + parameter
    with pytest.raises(ValueError, match='float32'):
        native_contracts.validate('controller_server', name, 1e-100, {name: .3})


@pytest.mark.parametrize('parameter', OPTIMIZER_FLOATS)
@pytest.mark.parametrize('value', [FLOAT32_MAX, FLOAT32_MIN, .6, 1.2])
def test_representable_optimizer_values_have_no_trial_ceiling(parameter, value):
    name = 'FollowPath.' + parameter
    native_contracts.validate('controller_server', name, value, {name: .3})


def test_zero_and_reverse_values_keep_their_existing_meaning():
    for key, value in [('gamma', 0.0), ('wz_max', 0.0), ('vx_min', -1.2)]:
        name = 'FollowPath.' + key
        native_contracts.validate('controller_server', name, value, {name: .3})


def test_mppi_field_width_is_not_imposed_on_other_double_consumers():
    native_contracts.validate('controller_server', 'unrelated_double', 1e100,
                              {'unrelated_double': .3})
    native_contracts.validate('other_node', 'FollowPath.temperature', 1e100,
                              {'FollowPath.temperature': .3})


def test_combination_also_checks_representation_after_expansion():
    data = controller()
    data['controller_server']['ros__parameters']['FollowPath']['temperature'] = 1e100
    with pytest.raises(ValueError, match='temperature.*float32'):
        check(data)


def test_terrain_fragment_does_not_acquire_an_implicit_controller():
    check({'terrain_analysis': {'ros__parameters': {'minRelZ': -.5, 'maxRelZ': .5}}})


@pytest.mark.parametrize('parameter,value', [
    ('temperature', FLOAT32_MIN), ('vx_std', 0.0), ('vy_std', -.2),
    ('vx_std', FLOAT32_MIN), ('wz_std', FLOAT32_MAX),
])
def test_optimizer_intermediate_reciprocals_and_variance_must_be_representable(parameter, value):
    data = controller()
    data['controller_server']['ros__parameters']['FollowPath'][parameter] = value
    with pytest.raises(ValueError, match='float32|variance'):
        check(data)


def test_footprint_critic_cannot_be_enabled_for_a_radius_only_costmap():
    data = controller()
    data['controller_server']['ros__parameters']['FollowPath']['ObstaclesCritic'] = {
        'consider_footprint': True}
    with pytest.raises(ValueError, match='footprint'):
        check(data)


@pytest.mark.parametrize('missing', ['controller_frequency', 'model_dt', 'time_steps'])
def test_active_mppi_relationship_does_not_invent_missing_defaults(missing):
    data = controller()
    values = data['controller_server']['ros__parameters']
    del (values if missing == 'controller_frequency' else values['FollowPath'])[missing]
    with pytest.raises(ValueError, match=missing):
        check(data)
