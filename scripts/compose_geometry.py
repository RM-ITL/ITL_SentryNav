#!/usr/bin/env python3
"""Generate nominal xacro constants and ordinary SDFs from one geometry profile."""

import argparse
import json
import math
from pathlib import Path
import sys
from xml.etree import ElementTree as ET

import yaml

from map_validation import load_yaml_document

WORKSPACE = Path(__file__).resolve().parents[1]
PROFILE = Path('src/sentry_description/config/geometry.yaml')
FRAGMENT = Path('src/sentry_description/urdf/geometry.generated.xacro')
TEMPLATE = Path('src/sentry_simulation/model_sources/sentry.sdf.in')
VARIANTS = {'legacy': ('sentry', 'legacy'), 'inverted_520': ('sentry_inverted', '520')}


def vector(value, name):
    if not isinstance(value, list) or len(value) != 3 or not all(
            type(item) in (int, float) and math.isfinite(item) for item in value):
        raise ValueError(name + ' must contain three finite numbers')
    return [float(item) for item in value]


def rotation(rpy):
    roll, pitch, yaw = rpy
    cr, sr, cp, sp, cy, sy = math.cos(roll), math.sin(roll), math.cos(pitch), math.sin(pitch), math.cos(yaw), math.sin(yaw)
    return [[cy*cp, cy*sp*sr-sy*cr, cy*sp*cr+sy*sr],
            [sy*cp, sy*sp*sr+cy*cr, sy*sp*cr-cy*sr], [-sp, cp*sr, cp*cr]]


def load(workspace):
    data = load_yaml_document((Path(workspace) / PROFILE).read_text())
    if not isinstance(data, dict) or type(data.get('schema_version')) is not int or data['schema_version'] != 1 or set(data) != {'schema_version', 'shared', 'presets'}:
        raise ValueError('Unsupported geometry profile structure')
    shared = data['shared']
    if not isinstance(shared, dict) or set(shared) != {
            'big_yaw_xyz', 'base_footprint_xyz', 'imu_xyz', 'imu_rpy', 'level_rounding_digits'}:
        raise ValueError('Invalid shared geometry keys')
    for name in ('big_yaw_xyz', 'base_footprint_xyz', 'imu_xyz', 'imu_rpy'):
        shared[name] = vector(shared[name], name)
    digits = shared['level_rounding_digits']
    if type(digits) is not int or not 0 <= digits <= 12:
        raise ValueError('level_rounding_digits must be an integer from 0 to 12')
    if shared['base_footprint_xyz'][:2] != [0., 0.] or shared['imu_rpy'] != [0., 0., 0.]:
        raise ValueError('Current contracts require vertical ground projection and aligned device IMU axes')
    if not isinstance(data['presets'], dict) or set(data['presets']) != set(VARIANTS):
        raise ValueError('Geometry presets must match the two supported launch choices')
    for name, preset in data['presets'].items():
        if set(preset) != {'model_directory', 'mount_xyz', 'mount_rpy'} or preset['model_directory'] != VARIANTS[name][0]:
            raise ValueError('Invalid geometry preset: ' + name)
        preset['mount_xyz'] = vector(preset['mount_xyz'], name + '.mount_xyz')
        preset['mount_rpy'] = vector(preset['mount_rpy'], name + '.mount_rpy')
    return data


def values(data, preset):
    shared, selected = data['shared'], data['presets'][preset]
    matrix = rotation(selected['mount_rpy'])
    level = [round(shared['big_yaw_xyz'][axis] + selected['mount_xyz'][axis] +
                   sum(matrix[axis][i] * shared['imu_xyz'][i] for i in range(3)),
                   shared['level_rounding_digits']) for axis in range(3)]
    ground = [*level[:2], shared['base_footprint_xyz'][2]]
    big_yaw = [round(a-b, shared['level_rounding_digits'])
               for a, b in zip(shared['big_yaw_xyz'], shared['base_footprint_xyz'])]
    return {'mount_pose': selected['mount_xyz'] + selected['mount_rpy'],
            'imu_pose': shared['imu_xyz'] + shared['imu_rpy'], 'big_yaw_pose': big_yaw + [0., 0., 0.],
            'level_xyz': level, 'ground_xyz': ground, 'imu_height': level[2] - ground[2]}


def numbers(items):
    return ' '.join(str(float(value)) for value in items)


def render(workspace):
    root = Path(workspace)
    data = load(root)
    properties = {name: numbers(data['shared'][name]) for name in ('big_yaw_xyz', 'base_footprint_xyz', 'imu_xyz', 'imu_rpy')}
    template = (root / TEMPLATE).read_text()
    outputs = {}
    for preset, (model, suffix) in VARIANTS.items():
        derived = values(data, preset)
        properties['mid360_mount_xyz_' + suffix] = numbers(derived['mount_pose'][:3])
        properties['mid360_mount_rpy_' + ('legacy' if preset == 'legacy' else 'inverted')] = numbers(derived['mount_pose'][3:])
        properties['imu_level_xyz_' + suffix] = numbers(derived['level_xyz'])
        properties['imu_ground_xyz_' + ('legacy' if preset == 'legacy' else 'inverted')] = numbers(derived['ground_xyz'])
        text = template
        substitutions = {'PRESET': preset, 'IMU_HEIGHT': str(round(derived['imu_height'], 5)),
                         'MOUNT_POSE': numbers(derived['mount_pose']), 'IMU_POSE': numbers(derived['imu_pose']),
                         'BIG_YAW_POSE': numbers(derived['big_yaw_pose'])}
        for name, value in substitutions.items():
            marker = '@' + name + '@'
            if marker not in text:
                raise ValueError('Template is missing ' + marker)
            text = text.replace(marker, value)
        if '@' in text:
            raise ValueError('Unresolved template marker')
        ET.fromstring(text)
        outputs[Path('src/sentry_simulation/models') / model / 'model.sdf'] = text
    fragment = '<?xml version="1.0"?>\n<!-- Generated by compose_geometry.py; edit config/geometry.yaml. -->\n'
    fragment += '<robot xmlns:xacro="http://www.ros.org/wiki/xacro" name="geometry_constants">\n'
    fragment += ''.join(f'  <xacro:property name="{name}" value="{value}" />\n' for name, value in properties.items())
    outputs[FRAGMENT] = fragment + '</robot>\n'
    return outputs


def check(workspace, write=False):
    errors = []
    for relative, expected in render(workspace).items():
        path = Path(workspace) / relative
        if path.is_file() and path.read_text() == expected:
            continue
        if write:
            temporary = path.with_suffix(path.suffix + '.tmp')
            temporary.write_text(expected)
            temporary.replace(path)
        else:
            errors.append(str(relative))
    return errors


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    action = parser.add_mutually_exclusive_group(required=True)
    action.add_argument('--check', action='store_true')
    action.add_argument('--write', action='store_true')
    parser.add_argument('--workspace', type=Path, default=WORKSPACE)
    args = parser.parse_args()
    try:
        errors = check(args.workspace, args.write)
        print(json.dumps({'passed': not errors, 'stale_outputs': errors,
                          'boundary': 'Nominal geometry consistency; not mechanical calibration.'}, indent=2))
        return 1 if errors else 0
    except (OSError, ValueError, TypeError, KeyError, ET.ParseError, yaml.YAMLError) as error:
        print(str(error), file=sys.stderr)
        return 1


if __name__ == '__main__':
    raise SystemExit(main())
