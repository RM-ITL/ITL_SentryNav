"""Pure frozen geometry generation shared by build and runtime application."""
import math
from pathlib import Path
from xml.etree import ElementTree as ET
from .core import load_yaml as load_yaml_document

PROFILE = Path('config/robot/geometry.yaml')

FRAGMENT = Path('src/sentry_description/urdf/geometry.generated.xacro')

TEMPLATE = Path('config/robot/simulation/sentry.sdf.in')

URDF_TEMPLATE = Path('config/robot/description/sentry.urdf.xacro.in')

URDF_OUTPUT = Path('src/sentry_description/urdf/sentry.urdf.xacro')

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

def load_bytes(raw):
    data = load_yaml_document(raw.decode())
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

def render_bytes(profile_raw, template_raw, urdf_raw):
    data = load_bytes(profile_raw)
    properties = {name: numbers(data['shared'][name]) for name in ('big_yaw_xyz', 'base_footprint_xyz', 'imu_xyz', 'imu_rpy')}
    template = template_raw.decode()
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
    fragment = '<?xml version="1.0"?>\n<!-- Generated by compose_geometry.py; edit config/robot/geometry.yaml. -->\n'
    fragment += '<robot xmlns:xacro="http://www.ros.org/wiki/xacro" name="geometry_constants">\n'
    fragment += ''.join(f'  <xacro:property name="{name}" value="{value}" />\n' for name, value in properties.items())
    outputs[FRAGMENT] = fragment + '</robot>\n'
    urdf = urdf_raw.decode()
    ET.fromstring(urdf)
    declaration, body = urdf.split('\n', 1)
    outputs[URDF_OUTPUT] = declaration + '\n<!-- Generated by compose_geometry.py; edit ' + str(URDF_TEMPLATE) + '. -->\n' + body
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

def render_snapshot(snapshot, root, assets):
    paths = ('sentry_description/config/geometry.yaml',
             'sentry_simulation/model_sources/sentry.sdf.in',
             'sentry_description/model_sources/sentry.urdf.xacro.in')
    raw = [snapshot.read('application/geometry/' + name, Path(root) / assets[name],
                         max_bytes=1024*1024) for name in paths]
    return {key: value.encode() for key, value in render_bytes(*raw).items()}


def render(workspace):
    from .plan import InputSnapshot
    from .layout import load_layout
    snapshot = InputSnapshot(); root = Path(workspace) / 'config'
    assets = load_layout(root, snapshot)['assets']
    result = render_snapshot(snapshot, root, assets)
    snapshot.verify()
    return {key: value.decode() for key, value in result.items()}
