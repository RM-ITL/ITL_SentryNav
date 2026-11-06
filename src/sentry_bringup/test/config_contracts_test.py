"""Parameter and geometry contracts with independent corrupted/cross-source fixtures."""

import math
from pathlib import Path
import shutil
import subprocess
import sys
from xml.etree import ElementTree as ET

import pytest
import yaml

ROOT = Path(__file__).parents[3]
sys.path.insert(0, str(ROOT / 'scripts'))
import compose_geometry as geometry
import config_contracts as contracts


@pytest.fixture
def workspace(tmp_path):
    root = tmp_path / 'workspace'
    for relative in ('scripts', 'config', 'src/sentry_config', 'src/sentry_description', 'src/sentry_simulation/model_sources',
                     'src/sentry_simulation/models', 'src/sentry_localization/config',
                     'src/sisyphus_nav/scripts', 'src/sisyphus_nav/config', 'src/sisyphus_nav/config_sources'):
        shutil.copytree(ROOT / relative, root / relative, ignore=shutil.ignore_patterns('__pycache__', '*.pyc'))
    return root


def edit(path, mutation):
    value = yaml.safe_load(path.read_text())
    mutation(value)
    path.write_text(yaml.safe_dump(value))


def failed(report, fragment):
    return any(not row['passed'] and fragment in row['name'] for row in report['checks'])


def test_current_source_contracts_and_ordinary_outputs_are_consistent():
    report = contracts.evaluate(ROOT)
    assert report['passed'], [row for row in report['checks'] if not row['passed']]
    assert len(report['checks']) >= 100


def test_mapping_drift_is_rejected_and_only_generated_output_is_repaired(workspace):
    source = workspace / contracts.TERRAIN_SOURCE
    original = source.read_bytes()
    mapping = workspace / contracts.MAPPING
    edit(mapping, lambda d: d['terrain_analysis']['ros__parameters'].update(decayTime='0.5'))
    assert contracts.mapping_check(workspace)
    assert not contracts.mapping_check(workspace, write=True)
    assert contracts.mapping_check(workspace) == []
    assert source.read_bytes() == original


def test_terrain_boolean_cannot_masquerade_as_float(workspace):
    edit(workspace / contracts.TERRAIN_SOURCE,
         lambda d: d['terrain_analysis']['ros__parameters'].update(quantileZ=True))
    contracts.mapping_check(workspace, write=True)
    assert failed(contracts.evaluate(workspace), 'terrain_analysis.quantileZ')


@pytest.mark.parametrize('change,expected', [
    ({'scanVoxelSize': 0.0}, 'scanVoxelSize'),
    ({'quantileZ': 1.2}, 'quantileZ'),
    ({'minRelZ': 1.0, 'maxRelZ': 0.0}, 'height_bounds'),
    ({'useSorting': 1}, 'useSorting'),
])
def test_terrain_invalid_units_ranges_and_types_are_rejected(workspace, change, expected):
    edit(workspace / contracts.TERRAIN_SOURCE,
         lambda d: d['terrain_analysis']['ros__parameters'].update(change))
    contracts.mapping_check(workspace, write=True)
    assert failed(contracts.evaluate(workspace), 'terrain_analysis.' + expected)


def test_voxel_column_cannot_exceed_nav2_bit_width(workspace):
    path = workspace / 'src/sisyphus_nav/config/nav2_params_terrain_static.yaml'
    edit(path, lambda d: d['local_costmap']['local_costmap']['ros__parameters']['intensity_voxel_layer'].update(z_voxels=17))
    assert failed(contracts.evaluate(workspace), 'local_costmap.z_voxels')


@pytest.mark.parametrize('values', [[0., 0., -1., .31, .52], [0., 0., .55, .52, .31],
                                    [0, 0, .55, .31, .52], [0., 0., float('nan'), .31, .52]])
def test_self_filter_requires_finite_double_groups_and_positive_volume(workspace, values):
    path = workspace / 'config/perception/self_filter_chassis_520_near.yaml'
    edit(path, lambda d: d['/**']['ros__parameters']['preprocess'].update(self_filter_cylinders=values))
    assert failed(contracts.evaluate(workspace), 'self_filter_chassis_520_near.yaml.cylinders')


def test_geometry_edit_reaches_both_xacro_and_sdf_without_changing_inertia(workspace):
    path = workspace / geometry.PROFILE
    old_model = ET.parse(workspace / 'src/sentry_simulation/models/sentry_inverted/model.sdf')
    old_mass = [node.text for node in old_model.findall('.//mass')]
    edit(path, lambda d: d['presets']['inverted_520']['mount_xyz'].__setitem__(2, .17))
    assert geometry.check(workspace)
    geometry.check(workspace, write=True)
    assert not geometry.check(workspace)
    expanded = subprocess.check_output(['xacro', str(workspace / 'src/sentry_description/urdf/sentry.urdf.xacro'),
                                        'lidar_mount:=inverted_520'], text=True)
    origin = ET.fromstring(expanded).find("joint[@name='big_yaw_link_to_mid360_frame']/origin")
    assert [float(x) for x in origin.get('xyz').split()] == [0., 0., .17]
    model = ET.parse(workspace / 'src/sentry_simulation/models/sentry_inverted/model.sdf')
    assert float(model.find(".//link[@name='mid360']/pose").text.split()[2]) == .17
    assert [node.text for node in model.findall('.//mass')] == old_mass
    assert geometry.values(geometry.load(workspace), 'inverted_520')['imu_height'] == pytest.approx(.57412)


@pytest.mark.parametrize('value', [[0., float('inf'), .16], [0., .16], ['0', 0., .16]])
def test_invalid_geometry_source_cannot_generate_outputs(workspace, value):
    edit(workspace / geometry.PROFILE, lambda d: d['presets']['inverted_520'].update(mount_xyz=value))
    with pytest.raises(ValueError):
        geometry.render(workspace)


def test_duplicate_geometry_keys_fail_before_generation(workspace):
    path = workspace / geometry.PROFILE
    path.write_text(path.read_text() + '\nschema_version: 1\n')
    with pytest.raises(ValueError):
        geometry.render(workspace)


def test_missing_geometry_output_is_not_silently_accepted(workspace):
    (workspace / geometry.FRAGMENT).unlink()
    assert str(geometry.FRAGMENT) in geometry.check(workspace)


def test_installed_configuration_drift_is_detected(workspace):
    for package, directories in {'sentry_description': ('config', 'urdf'),
                                 'sentry_localization': ('config',),
                                 'sisyphus_nav': ('config',), 'sentry_simulation': ('models',)}.items():
        for directory in directories:
            shutil.copytree(workspace / 'src' / package / directory,
                            workspace / 'install' / package / 'share' / package / directory)
    from sentry_config.layout import load_layout
    for destination, source in load_layout(workspace / 'config')['assets'].items():
        package, relative = destination.split('/', 1)
        target = workspace / 'install' / package / 'share' / package / relative
        target.parent.mkdir(parents=True, exist_ok=True)
        shutil.copy2(workspace / 'config' / source, target)
    config_prefix = workspace / 'install/sentry_config'
    shutil.copytree(workspace / 'config', config_prefix / 'share/sentry_config/config')
    python_relative = f'local/lib/python{sys.version_info.major}.{sys.version_info.minor}/dist-packages'
    shutil.copytree(workspace / 'src/sentry_config/sentry_config', config_prefix / python_relative / 'sentry_config')
    hook = config_prefix / 'share/sentry_config/environment/pythonpath.dsv'
    hook.parent.mkdir(parents=True)
    hook.write_text('prepend-non-duplicate;PYTHONPATH;' + python_relative + '\n')
    assert contracts.evaluate(workspace, installed=True)['passed']
    target = workspace / 'install/sentry_localization/share/sentry_localization/config/mapping_terrain.yaml'
    target.write_text(target.read_text() + '# changed install\n')
    assert failed(contracts.evaluate(workspace, installed=True), 'installed.src/sentry_localization/config/mapping_terrain.yaml')


def test_source_index_includes_functional_yaml_and_robot_templates():
    import config_inventory
    result = config_inventory.inventory(ROOT, package='sentry_localization')
    paths = {row['path'] for row in result['files']}
    assert result['shared_root_config_included'] is True
    assert not result['errors']
    assert {'config/localization/point_lio_mid360.yaml', 'config/perception/costmap.yaml',
            'config/control/controller.yaml', 'config/robot/description/sentry.urdf.xacro.in'} <= paths


def test_root_urdf_template_is_the_only_edit_source(workspace):
    template = workspace / geometry.URDF_TEMPLATE
    before = (workspace / geometry.URDF_OUTPUT).read_bytes()
    template.write_text(template.read_text().replace('name="chassis_link" length="0.42"',
                                                    'name="chassis_link" length="0.43"'))
    assert geometry.check(workspace) == [str(geometry.URDF_OUTPUT)]
    assert (workspace / geometry.URDF_OUTPUT).read_bytes() == before
    assert not geometry.check(workspace, write=True)
    assert not geometry.check(workspace)


def test_common_lio_change_propagates_without_editing_a_second_full_profile(workspace):
    from sentry_config import localizationgen
    edit(workspace / 'config/localization/point_lio_mid360.yaml',
         lambda d: d['/**']['ros__parameters'].update(filter_size_map=.4))
    assert localizationgen.check(workspace)
    assert not localizationgen.check(workspace, write=True)
    output = workspace / 'src/sentry_localization' / localizationgen.OUTPUT
    assert yaml.safe_load(output.read_text())['/**']['ros__parameters']['filter_size_map'] == .4
    assert not localizationgen.check(workspace)
