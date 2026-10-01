#!/usr/bin/env python3
"""Check shared terrain, parameter types/bounds, frame contracts and installed assets."""

import argparse
import copy
import importlib.util
import json
import math
from pathlib import Path
import sys

import yaml

from compose_geometry import check as check_geometry, load as load_geometry, values as geometry_values
from map_validation import load_yaml_document

WORKSPACE = Path(__file__).resolve().parents[1]
TERRAIN_SOURCE = Path('src/sisyphus_nav/config_sources/terrain.yaml')
MAPPING = Path('src/sentry_localization/config/mapping_terrain.yaml')
NODES = ('loam_interface', 'terrain_analysis', 'terrain_analysis_ext')


def read(path):
    value = load_yaml_document(Path(path).read_text())
    if not isinstance(value, dict):
        raise ValueError('Expected a parameter mapping: ' + str(path))
    return value


def equal(left, right):
    if type(left) is not type(right):
        return False
    if isinstance(left, dict):
        return left.keys() == right.keys() and all(equal(left[k], right[k]) for k in left)
    if isinstance(left, list):
        return len(left) == len(right) and all(equal(a, b) for a, b in zip(left, right))
    return left == right


def mapping_parameters(workspace):
    source = read(Path(workspace) / TERRAIN_SOURCE)
    result = {}
    for node in NODES:
        parameters = copy.deepcopy(source[node]['ros__parameters'])
        parameters['use_sim_time'] = False
        result[node] = {'ros__parameters': parameters}
    return result


def mapping_check(workspace, write=False):
    path = Path(workspace) / MAPPING
    expected = mapping_parameters(workspace)
    if path.is_file() and equal(read(path), expected):
        return []
    if write:
        temporary = path.with_suffix('.yaml.tmp')
        temporary.write_text('# Generated from sisyphus_nav/config_sources/terrain.yaml; edit the shared source.\n' +
                             yaml.safe_dump(expected, sort_keys=False, allow_unicode=True))
        temporary.replace(path)
        return []
    return [str(MAPPING)]


def evaluate(workspace, installed=False, install_base=None):
    root = Path(workspace)
    checks = []

    def check(name, passed, actual=None, expected=None, source=''):
        checks.append(dict(name=name, passed=bool(passed), actual=repr(actual), expected=repr(expected), source=source))

    def number(name, value, *, kind=float, minimum=None, maximum=None, strict_min=False, source=''):
        valid = type(value) is kind and math.isfinite(value)
        if valid and minimum is not None:
            valid = value > minimum if strict_min else value >= minimum
        if valid and maximum is not None:
            valid = value <= maximum
        check(name, valid, value, f'{kind.__name__}: {"(" if strict_min else "["}{minimum}, {maximum}]', source)
        return valid

    def ordered(name, parameters, low, high, source):
        a, b = parameters.get(low), parameters.get(high)
        valid = type(a) is float and type(b) is float and math.isfinite(a) and math.isfinite(b) and a < b
        check(name, valid, [a, b], low + ' < ' + high, source)

    check('mapping_shared_source', not mapping_check(root), source=str(TERRAIN_SOURCE))
    check('geometry_generated_outputs', not check_geometry(root), source='src/sentry_description/config/geometry.yaml')
    mapping = read(root / MAPPING)
    loam = mapping['loam_interface']['ros__parameters']
    for key, expected in {'base_frame': 'mid360_imu_ground_frame', 'lidar_frame': 'mid360_imu_level_frame',
                          'odom_frame': 'odom', 'state_estimation_topic': 'aft_mapped_to_init',
                          'registered_scan_topic': 'cloud_registered'}.items():
        check('loam.' + key, loam.get(key) == expected, loam.get(key), expected, str(MAPPING))
    for node in NODES[1:]:
        parameters = mapping[node]['ros__parameters']
        implementation = 'src/' + node + '/src/' + ('terrainAnalysis.cpp' if node == 'terrain_analysis' else 'terrainAnalysisExt.cpp')
        for key in ('scanVoxelSize', 'vehicleHeight', 'voxelTimeUpdateThre'):
            number(node + '.' + key, parameters.get(key), minimum=0., strict_min=True, source=implementation)
        for key in ('decayTime', 'noDecayDis', 'clearingDis', 'disRatioZ'):
            number(node + '.' + key, parameters.get(key), minimum=0., source=implementation)
        number(node + '.quantileZ', parameters.get('quantileZ'), minimum=0., maximum=1., source=implementation)
        number(node + '.voxelPointUpdateThre', parameters.get('voxelPointUpdateThre'), kind=int, minimum=1, source=implementation)
        for key in ('useSorting', 'use_sim_time'):
            check(node + '.' + key, type(parameters.get(key)) is bool, parameters.get(key), 'bool', implementation)
        bounds = ('minRelZ', 'maxRelZ') if node == 'terrain_analysis' else ('lowerBoundZ', 'upperBoundZ')
        ordered(node + '.height_bounds', parameters, *bounds, implementation)
    local, extended = (mapping[node]['ros__parameters'] for node in NODES[1:])
    ordered('terrain.vertical_fov_degrees', local, 'minDyObsVFOV', 'maxDyObsVFOV', 'src/terrain_analysis/src/terrainAnalysis.cpp')
    number('terrain_ext.localTerrainMapTimeout', extended.get('localTerrainMapTimeout'), minimum=0., strict_min=True,
           source='src/terrain_analysis_ext/src/terrainAnalysisExt.cpp')
    check('terrain.vehicle_height_shared', equal(local['vehicleHeight'], extended['vehicleHeight']),
          [local['vehicleHeight'], extended['vehicleHeight']], 'same metres above estimated ground', str(TERRAIN_SOURCE))

    projection_path = Path('src/sentry_localization/config/mapping_projection.yaml')
    projection = read(root / projection_path)['mapping_pointcloud_to_laserscan']['ros__parameters']
    for low, high in (('min_height', 'max_height'), ('min_intensity', 'max_intensity'),
                      ('range_min', 'range_max'), ('angle_min', 'angle_max')):
        ordered('projection.' + low + '_bounds', projection, low, high, str(projection_path))
    for key in ('angle_increment', 'scan_time', 'transform_tolerance'):
        number('projection.' + key, projection.get(key), minimum=0., strict_min=True, source=str(projection_path))
    check('projection.frame', projection.get('target_frame') == 'fake_yaw_base', projection.get('target_frame'),
          'fake_yaw_base', str(projection_path))
    check('projection.terrain_height', equal(projection['max_intensity'], local['vehicleHeight']),
          projection['max_intensity'], local['vehicleHeight'], str(projection_path))

    lio_path = Path('src/sentry_localization/config/point_lio_mid360.yaml')
    lio = read(root / lio_path)['/**']['ros__parameters']
    for key in ('filter_size_surf', 'filter_size_map'):
        number('lio.' + key, lio.get(key), minimum=0., strict_min=True, source='src/point_lio/src/laserMapping.cpp')
    number('lio.blind', lio['preprocess'].get('blind'), minimum=0., source='src/point_lio/src/preprocess.cpp')
    number('lio.point_filter_num', lio.get('point_filter_num'), kind=int, minimum=1, source='src/point_lio/src/preprocess.cpp')
    for key in ('imu_time_inte', 'lidar_time_inte'):
        number('lio.mapping.' + key, lio['mapping'].get(key), minimum=0., strict_min=True, source='src/point_lio/src/parameters.cpp')
    for name, expected in (('lid_topic', '/sensor/mid360/lidar'), ('imu_topic', '/sensor/mid360/imu')):
        check('lio.input.' + name, lio['common'].get(name) == expected, lio['common'].get(name), expected, str(lio_path))
    for path in sorted((root / 'src/sentry_localization/config').glob('self_filter*.yaml')):
        parameters = read(path)['/**']['ros__parameters']['preprocess']
        cylinders = parameters.get('self_filter_cylinders')
        valid = (isinstance(cylinders, list) and bool(cylinders) and len(cylinders) % 5 == 0 and
                 all(type(value) is float and math.isfinite(value) for value in cylinders))
        if valid:
            valid = all(cylinders[i+2] > 0 and cylinders[i+3] < cylinders[i+4] for i in range(0, len(cylinders), 5))
        check(path.name + '.cylinders', valid, cylinders, '[x,y,r>0,zmin<zmax] double groups', 'src/point_lio/src/preprocess.cpp')
        check(path.name + '.enable', type(parameters.get('self_filter_enable')) is bool,
              parameters.get('self_filter_enable'), 'bool', str(path.relative_to(root)))

    spec = importlib.util.spec_from_file_location('nav_config_composer', root / 'src/sisyphus_nav/scripts/compose_nav2_params.py')
    composer = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(composer)
    for profile, filename in composer.OUTPUTS.items():
        expected, _ = composer.compose(profile)
        current = read(root / 'src/sisyphus_nav/config' / filename)
        check(filename + '.generated', equal(current, expected), source='src/sisyphus_nav/config_sources')
        for node in ('local_costmap', 'global_costmap'):
            params = current[node][node]['ros__parameters']
            number(filename + '.' + node + '.resolution', params.get('resolution'), minimum=0., strict_min=True,
                   source='Nav2 costmap_2d')
            number(filename + '.' + node + '.robot_radius', params.get('robot_radius'), minimum=0., strict_min=True,
                   source='Nav2 costmap_2d')
            check(filename + '.' + node + '.frame', params.get('robot_base_frame') == 'fake_yaw_base',
                  params.get('robot_base_frame'), 'fake_yaw_base', 'src/sisyphus_nav/launch/sisyphus_bringup.launch.py')
            layer = params.get('intensity_voxel_layer')
            if layer is None:
                continue
            number(filename + '.' + node + '.z_voxels', layer.get('z_voxels'), kind=int, minimum=1, maximum=16,
                   source='Nav2 voxel_grid 16-bit column representation')
            number(filename + '.' + node + '.z_resolution', layer.get('z_resolution'), minimum=0., strict_min=True,
                   source='src/pb_nav2_plugins/src/layers/intensity_voxel_layer.cpp')
            ordered(filename + '.' + node + '.z_bounds', layer, 'min_obstacle_height', 'max_obstacle_height', filename)
            ordered(filename + '.' + node + '.intensity_bounds', layer, 'min_obstacle_intensity', 'max_obstacle_intensity', filename)
            check(filename + '.' + node + '.ground_height_policy',
                  equal(layer['max_obstacle_intensity'], local['vehicleHeight']) and
                  equal(layer['min_obstacle_intensity'], projection['min_intensity']),
                  [layer['min_obstacle_intensity'], layer['max_obstacle_intensity']],
                  [projection['min_intensity'], local['vehicleHeight']], str(TERRAIN_SOURCE))
    geometry = load_geometry(root)
    for preset in geometry['presets']:
        derived = geometry_values(geometry, preset)
        number('geometry.' + preset + '.imu_height_m', derived['imu_height'], minimum=0., strict_min=True,
               source='src/sentry_description/config/geometry.yaml')
    if installed:
        assets = [MAPPING, projection_path, lio_path,
                  Path('src/sentry_description/config/geometry.yaml'),
                  Path('src/sentry_description/urdf/geometry.generated.xacro'),
                  Path('src/sentry_description/urdf/sentry.urdf.xacro')]
        assets += [Path('src/sisyphus_nav/config') / name for name in composer.OUTPUTS.values()]
        assets += [path.relative_to(root) for path in (root / 'src/sentry_localization/config').glob('self_filter*.yaml')]
        assets += [Path('src/sentry_simulation/models') / model / 'model.sdf'
                   for model in ('sentry', 'sentry_inverted')]
        for source in assets:
            package = source.parts[1]
            prefix = Path(install_base) if install_base else root / 'install'
            target = prefix / package / 'share' / package / Path(*source.parts[2:])
            check('installed.' + str(source), target.is_file() and target.read_bytes() == (root / source).read_bytes(),
                  str(target), 'same source bytes', str(source))
    return {'passed': all(row['passed'] for row in checks), 'checks': checks,
            'boundary': 'Current source/installed configuration consistency. Launch overrides and live parameters still require capture.',
            'notes': ['Mapping/navigation share terrain source; clock remains an explicit launch override.',
                      'MPPI critic inflation defaults require runtime/version evidence; this check does not tune them.',
                      'Nominal geometry and self-filter radius do not certify measured body envelope or obstacle safety.']}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    action = parser.add_mutually_exclusive_group(required=True)
    action.add_argument('--check', action='store_true')
    action.add_argument('--mapping-check', action='store_true')
    action.add_argument('--write-mapping', action='store_true')
    parser.add_argument('--installed', action='store_true')
    parser.add_argument('--install-base', type=Path, help='Explicit isolated colcon install base; default workspace/install')
    parser.add_argument('--workspace', type=Path, default=WORKSPACE)
    parser.add_argument('--output', type=Path)
    args = parser.parse_args()
    try:
        if args.mapping_check or args.write_mapping:
            errors = mapping_check(args.workspace, args.write_mapping)
            result = {'passed': not errors, 'stale_outputs': errors}
        else:
            result = evaluate(args.workspace, args.installed, args.install_base)
        text = json.dumps(result, ensure_ascii=False, indent=2, allow_nan=False) + '\n'
        if args.output:
            args.output.write_text(text)
        print(text, end='')
        return 0 if result['passed'] else 1
    except (OSError, ValueError, KeyError, TypeError, yaml.YAMLError) as error:
        print('Configuration contract error: ' + str(error), file=sys.stderr)
        return 1


if __name__ == '__main__':
    raise SystemExit(main())
