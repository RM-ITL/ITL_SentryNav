"""Cold-start MPPI 1.1.20 representation and optimizer relationships.

These are implementation constraints, not trial speeds or performance ceilings.
optimizer_settings.hpp / constraints.hpp store the listed fields as float;
Optimizer::setOffset uses a double controller period and float model_dt with a
1e-6 comparison. A shifted sequence reads index 1 and the penultimate element.
This module neither supplies defaults nor changes the requested ROS values.
"""
import math
import struct

PLUGIN = 'nav2_mppi_controller::MPPIController'
FLOAT32_MAX = float.fromhex('0x1.fffffep+127')
FLOAT32_PARAMETERS = frozenset('FollowPath.' + name for name in (
    'model_dt', 'temperature', 'gamma', 'vx_max', 'vx_min', 'vy_max', 'wz_max',
    'vx_std', 'vy_std', 'wz_std',
    'ConstraintCritic.cost_weight', 'GoalCritic.cost_weight',
    'GoalCritic.threshold_to_consider', 'PathAlignCritic.cost_weight',
    'PathAlignCritic.threshold_to_consider', 'PathAlignCritic.max_path_occupancy_ratio',
    'PathFollowCritic.cost_weight', 'PathFollowCritic.threshold_to_consider',
    'ObstaclesCritic.repulsion_weight', 'ObstaclesCritic.critical_weight',
    'ObstaclesCritic.collision_cost', 'ObstaclesCritic.collision_margin_distance',
    'ObstaclesCritic.near_goal_distance', 'ObstaclesCritic.cost_scaling_factor',
    'ObstaclesCritic.inflation_radius'))


def validate_float32(name, value, *, consumer='MPPI'):
    """Check the actual optimizer field; return its rounded value for comparisons."""
    if type(value) is not float or not math.isfinite(value):
        raise ValueError(name + ': expected a finite float for ' + consumer + ' float32 storage')
    if abs(value) > FLOAT32_MAX:
        raise ValueError(name + ': exceeds the ' + consumer + ' float32 representation')
    narrowed = struct.unpack('=f', struct.pack('=f', value))[0]
    if value != 0.0 and narrowed == 0.0:
        raise ValueError(name + ': nonzero value underflows ' + consumer + ' float32 storage')
    return narrowed


def validate_controller(parameters):
    """Validate final flattened controller parameters; return the cold-start shift flag.

    Run after profile/entry expansion as well as on complete native documents.
    Other consumers' double fields must not inherit these float32 bounds.
    """
    if parameters.get('FollowPath.plugin') != PLUGIN:
        raise ValueError('controller_server: unsupported MPPI plugin contract')
    required = ('controller_frequency', 'FollowPath.model_dt', 'FollowPath.time_steps')
    for name in required:
        if name not in parameters:
            raise ValueError('controller_server: missing MPPI relationship input ' + name)
    narrowed = {name: validate_float32(name, parameters[name])
                for name in FLOAT32_PARAMETERS if name in parameters}
    for name in ('FollowPath.model_dt', 'FollowPath.temperature'):
        if name in narrowed and narrowed[name] <= 0.0:
            raise ValueError(name + ': MPPI requires a positive float32 value')
    if 'FollowPath.temperature' in narrowed:
        validate_float32('FollowPath.temperature.inverse', 1.0 / narrowed['FollowPath.temperature'])

    frequency = parameters['controller_frequency']
    if type(frequency) is not float or not math.isfinite(frequency) or frequency <= 0.0:
        raise ValueError('controller_frequency: expected a finite positive double')
    period = 1.0 / frequency
    # rclcpp::WallRate converts duration<double>(1/rate) to integer nanoseconds.
    # A zero/overflowing duration cannot implement this requested positive rate.
    if not 1.0 <= period * 1e9 < 2**63:
        raise ValueError('controller_frequency: period is not representable as positive int64 nanoseconds')

    steps = parameters['FollowPath.time_steps']
    # Optimizer::getParams first reads getParam(..., 56) through signed C++ int
    # before assigning its unsigned field. This is not a compute-budget limit.
    if type(steps) is not int or not 1 <= steps <= 2**31 - 1:
        raise ValueError('FollowPath.time_steps: expected a positive representable C++ int')
    model_dt = narrowed['FollowPath.model_dt']
    epsilon = 1e-6  # Exact branch constant in Nav2 1.1.20 Optimizer::setOffset.
    if period + epsilon < model_dt:
        shift = False
    elif abs(period - model_dt) < epsilon:
        shift = True
    else:
        raise ValueError(
            'controller_frequency / FollowPath.model_dt: controller period is incompatible '
            'with the float32 model_dt (Nav2 1.1.20 setOffset)')
    if shift and steps < 2:
        raise ValueError('FollowPath.time_steps: shifted control sequence requires at least two elements')
    for name in ('FollowPath.batch_size', 'FollowPath.iteration_count'):
        if name in parameters and (type(parameters[name]) is not int or
                                   not 1 <= parameters[name] <= 2**31 - 1):
            raise ValueError(name + ': expected a positive representable C++ int')
    for name, value in parameters.items():
        if name.endswith(('.cost_power', '.offset_from_furthest')) or name == 'FollowPath.retry_attempt_limit':
            if type(value) is not int or not 0 <= value <= 2**31 - 1:
                raise ValueError(name + ': expected a non-negative representable C++ integer')
    for name in ('FollowPath.vx_std', 'FollowPath.vy_std', 'FollowPath.wz_std'):
        if name in narrowed:
            if narrowed[name] <= 0:
                raise ValueError(name + ': MPPI divides by the sampling variance; it must be positive')
            variance = validate_float32(name + '.variance', narrowed[name] ** 2)
            validate_float32(name + '.inverse_variance', 1.0 / variance)
    if ('FollowPath.vx_min' in narrowed and 'FollowPath.vx_max' in narrowed and
            narrowed['FollowPath.vx_min'] > narrowed['FollowPath.vx_max']):
        raise ValueError('FollowPath.vx_min: must not exceed FollowPath.vx_max')
    return shift
