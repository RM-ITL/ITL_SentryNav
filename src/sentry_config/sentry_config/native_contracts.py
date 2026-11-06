"""Native parameter type/implementation contracts, not per-entry tuning permission.

Factory documents supply types for their declared fields. The shipped declaration
catalog adds supported optional fields absent from factory YAML. Updating a node's
implementation updates its catalog; changing an ordinary value needs no registry edit.
"""
import json
import math
from pathlib import Path

from .mppi_contract import FLOAT32_PARAMETERS, validate_float32

CATALOG_PATH = Path(__file__).with_name('native_parameter_catalog.json')
# Installed Nav2 1.1.20 declarations absent in the project factory YAML.
# These are type contracts, not defaults, approval ceilings or per-profile allowlists.
NAV2_OPTIONAL = {
    'controller_server': {
        **dict.fromkeys(('FollowPath.vx_std', 'FollowPath.vy_std', 'FollowPath.wz_std',
                        'FollowPath.prune_distance', 'FollowPath.reset_period',
                        'FollowPath.PathFollowCritic.threshold_to_consider',
                        'FollowPath.PathAlignCritic.max_path_occupancy_ratio',
                        'FollowPath.ObstaclesCritic.cost_scaling_factor',
                        'FollowPath.ObstaclesCritic.inflation_radius'), 'float'),
        **dict.fromkeys(('FollowPath.retry_attempt_limit',
                        'FollowPath.PathFollowCritic.offset_from_furthest',
                        'FollowPath.PathAlignCritic.offset_from_furthest',
                        'FollowPath.PathAlignCritic.trajectory_point_step'), 'int'),
        'FollowPath.regenerate_noises': 'bool', 'FollowPath.visualize': 'bool',
        'FollowPath.PathAlignCritic.use_path_orientations': 'bool',
    },
}
# Names below encode real algorithm preconditions, not trial operating points.
POSITIVE = frozenset(('filter_size_surf', 'filter_size_map', 'mapping.acc_norm',
    'mapping.satu_acc', 'mapping.satu_gyro', 'mapping.imu_time_inte', 'mapping.lidar_time_inte',
    'mapping.ivox_grid_resolution', 'scanVoxelSize', 'FollowPath.temperature',
    'FollowPath.model_dt', 'inflation_layer.cost_scaling_factor', 'resolution',
    'angle_increment', 'scan_time'))
POSITIVE_COUNTS = frozenset(('point_filter_num', 'init_map_size', 'common.con_frame_num',
    'preprocess.scan_line', 'preprocess.scan_rate', 'FollowPath.iteration_count',
    'FollowPath.batch_size', 'FollowPath.time_steps', 'FollowPath.PathAlignCritic.trajectory_point_step'))
NONNEGATIVE = frozenset(('preprocess.blind', 'decayTime', 'FollowPath.gamma',
    'inflation_layer.inflation_radius', 'mapping.vel_cov', 'mapping.lidar_meas_cov',
    'mapping.acc_cov_input', 'mapping.gyr_cov_input', 'mapping.acc_cov_output',
    'mapping.gyr_cov_output', 'mapping.b_acc_cov', 'mapping.b_gyr_cov',
    'mapping.imu_meas_acc_cov', 'mapping.imu_meas_omg_cov'))
STRUCTURAL = frozenset(('use_sim_time', 'publish.tf_send_en', 'common.lid_topic',
    'common.imu_topic', 'preprocess.lidar_type', 'preprocess.timestamp_unit',
    'transform_publish_period', 'robot_base_frame', 'base_frame', 'lidar_frame',
    'intensity_voxel_layer.combination_method', 'intensity_voxel_layer.enabled',
    'static_layer.enabled', 'static_layer.footprint_clearing_enabled',
    'intensity_voxel_layer.footprint_clearing_enabled', 'track_unknown_space',
    'use_maximum', 'rolling_window', 'inflation_layer.inflate_around_unknown',
    'GridBased.allow_unknown', 'FollowPath.motion_model'))


def catalog():
    # This is installed package metadata, never a path under --config.
    return json.loads(CATALOG_PATH.read_text())


def kind(value):
    if type(value) in (bool, int, float, str):
        return type(value).__name__
    if type(value) is list:
        if not value:
            return 'array'
        types = {kind(item) for item in value}
        if len(types) == 1:
            return types.pop() + '_array'
    raise ValueError('Unsupported native parameter representation')


def validate(node, name, value, factory, *, derived=None):
    label = node + '.' + name
    expected = kind(factory[name]) if name in factory else (
        catalog().get(node, {}).get(name) or NAV2_OPTIONAL.get(node, {}).get(name))
    if expected is None:
        raise ValueError(label + ': unknown parameter (no installed declaration/type contract)')
    actual = kind(value)
    if expected == 'array':
        valid_type = actual == 'array' or actual in ('float_array', 'int_array')
    else:
        valid_type = expected == actual
    if not valid_type:
        raise ValueError(label + ': expected ' + expected + ', got ' + actual)
    if node == 'controller_server' and name in FLOAT32_PARAMETERS:
        validate_float32(label, value)
    if node == 'point_lio' and name in ('mapping.plane_thr', 'mapping.det_range'):
        validate_float32(label, value, consumer='Point-LIO')
    voxel = ((node == 'point_lio' and name in ('filter_size_surf', 'filter_size_map',
                                               'mapping.ivox_grid_resolution')) or
             (node in ('terrain_analysis', 'terrain_analysis_ext') and name == 'scanVoxelSize'))
    if voxel:
        leaf = validate_float32(label, value, consumer='voxel filter')
        if leaf <= 0:
            raise ValueError(label + ': voxel leaf size must be positive')
        validate_float32(label + '.inverse_leaf_size', 1.0 / leaf, consumer='voxel filter')
    for number in (value if isinstance(value, list) else [value]):
        if type(number) is float and not math.isfinite(number):
            raise ValueError(label + ': must be finite')
        if type(number) is int and not -(2**31) <= number <= 2**31-1:
            raise ValueError(label + ': native C++ integer representation overflow')
    if name in STRUCTURAL or expected in ('str', 'str_array'):
        target = (derived or {}).get(name, factory.get(name))
        if name not in factory or value != factory[name] or type(value) is not type(factory[name]):
            if value != target or type(value) is not type(target):
                raise ValueError(label + ': structural/entry-derived value conflict')
    if name in POSITIVE and value <= 0:
        raise ValueError(label + ': algorithm requires a positive value')
    if name in POSITIVE_COUNTS and (type(value) is not int or value < 1):
        raise ValueError(label + ': algorithm requires a positive integer')
    if name in NONNEGATIVE and value < 0:
        raise ValueError(label + ': algorithm requires a non-negative value')
    if name == 'quantileZ' and not 0 <= value <= 1:
        raise ValueError(label + ': quantile must be in [0, 1]')
    if name.endswith('.z_voxels') and not 1 <= value <= 16:
        raise ValueError(label + ': voxel bitset requires 1..16 bins')
    sizes = {'mapping.gravity': 3, 'mapping.gravity_init': 3, 'mapping.extrinsic_T': 3,
             'mapping.extrinsic_R': 9, 'prior_pcd.init_pose': 3}
    if name in sizes and (not isinstance(value, list) or len(value) != sizes[name]):
        raise ValueError(label + ': invalid vector length')
    if name == 'preprocess.self_filter_boxes' and len(value) % 6:
        raise ValueError(label + ': boxes require groups of six coordinates')
    if name == 'preprocess.self_filter_cylinders' and len(value) % 5:
        raise ValueError(label + ': cylinders require groups of five coordinates')
    if node == 'point_lio':
        if name == 'preprocess.scan_line' and not 1 <= value <= 128:
            raise ValueError(label + ': Point-LIO has a fixed 128-line buffer')
        if name == 'ivox_nearby_type' and value not in (0, 6, 18, 26):
            raise ValueError(label + ': unsupported neighbourhood; refusing silent fallback to 18')
        if name in ('mapping.gravity', 'mapping.gravity_init') and not any(value):
            raise ValueError(label + ': Point-LIO requires a nonzero gravity vector')
        if name == 'preprocess.self_filter_boxes':
            for offset in range(0, len(value), 6):
                if any(value[offset + axis] > value[offset + axis + 3] for axis in range(3)):
                    raise ValueError(label + ': box minimum exceeds maximum')
        if name == 'preprocess.self_filter_cylinders':
            for offset in range(0, len(value), 5):
                if value[offset + 2] <= 0 or value[offset + 3] >= value[offset + 4]:
                    raise ValueError(label + ': cylinder requires radius > 0 and min_z < max_z')
