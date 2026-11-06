"""Geometry and map contracts for the first-trial simulation fixture."""
import json
import math
from pathlib import Path
import runpy
import sys
import xml.etree.ElementTree as ET

import numpy as np
import pytest
import yaml

PACKAGE = Path(__file__).parents[1]
sys.path.insert(0, str(PACKAGE))
from sentry_simulation.production_map import write_map


def test_nominal_body_changes_only_chassis_box_and_retains_lidar_geometry():
    module = runpy.run_path(str(PACKAGE / 'launch/gazebo.launch.py'))
    original = (PACKAGE / 'models/sentry_inverted/model.sdf').read_text()
    assert module['_body_profile_model_xml'](original, 'legacy') == original
    modified = module['_body_profile_model_xml'](original, 'nominal_520')
    before, after = ET.fromstring(original), ET.fromstring(modified)
    for name in ('mid360', 'mid360_imu', 'big_yaw'):
        old = before.find(f"model/link[@name='{name}']")
        new = after.find(f"model/link[@name='{name}']")
        if old is not None:
            assert ET.tostring(old) == ET.tostring(new)
    size = after.findtext("model/link[@name='chassis']/collision/geometry/box/size")
    assert [float(v) for v in size.split()[:2]] == [.52, .50]
    with pytest.raises(RuntimeError):
        module['_body_profile_model_xml'](original, 'unknown')


def test_map_rotates_world_geometry_into_initial_odom_frame(tmp_path):
    path = write_map(PACKAGE / 'worlds/height_gate_test.sdf', tmp_path, math.pi/2, .1, -.2)
    config = yaml.safe_load(path.read_text())
    raw = (tmp_path / config['image']).read_bytes().split(b'\n', 3)[3]
    grid = np.frombuffer(raw, dtype=np.uint8).reshape(480, 480)
    def cell(x, y):
        ox, oy, _ = config['origin'];r = config['resolution']
        return grid[479-int((y-oy)/r), int((x-ox)/r)]
    # obstacle_low world (2, 1.6) -> map (-1.5, 1.8).
    assert cell(-1.5, 1.8) == 0
    assert cell(.1, -.2) == 254
    assert cell(.1, 7.8) == 0
    assert cell(11., 11.) == 205
    identity = json.loads((tmp_path/'map_identity.json').read_text())
    assert len(identity['boxes']) == 7


def test_map_uses_captured_world_bytes_without_reopening_the_path(tmp_path):
    source = tmp_path / 'selected.sdf'
    captured = (PACKAGE / 'worlds/height_gate_test.sdf').read_bytes()
    source.write_text('invalid replacement after capture')
    path = write_map(source, tmp_path, 0.0, 0.0, 0.0, world_bytes=captured)
    assert path.is_file()
    identity = json.loads((tmp_path / 'map_identity.json').read_text())
    assert identity['world'] == str(source) and len(identity['boxes']) == 7


def test_production_profile_keeps_gate_and_routes_executor_through_pty(tmp_path, monkeypatch):
    monkeypatch.setenv("ROS_DOMAIN_ID", "218")
    monkeypatch.setenv("IGN_PARTITION", "test_production_profile")
    from launch import LaunchContext
    module = runpy.run_path(str(PACKAGE/'launch/production_sim.launch.py'))
    context = LaunchContext()
    context.launch_configurations.update(output_dir=str(tmp_path/'attempt'), robot_radius='.361')
    actions = module['setup'](context)
    from launch.actions import IncludeLaunchDescription
    include=next(a for a in actions[2].get_sub_entities() if isinstance(a,IncludeLaunchDescription))
    arguments = dict(include.launch_arguments)
    from sentry_config.plan import load_bundle
    plan=load_bundle(arguments['bundle']).document
    gate=plan['processes']['gate']['nodes']['/safety_gate']
    assert gate['enabled'] is True and gate['require_bridge_status'] is True
    assert gate['startup_inhibit'] is True and gate['cmd_vel_timeout_s']==.2
    assert plan['processes']['sim_executor']['nodes']['/sim_chassis_executor']['input_topic']=='/sim/serial_cmd_vel'
    assert plan['stages']['controller']=='navigation'
    assert plan['resources']['map_yaml']['kind']=='deferred_map'
    context.launch_configurations.update(output_dir=str(tmp_path/'invalid'), robot_radius='.25')
    with pytest.raises(RuntimeError, match='enclose'):
        module['setup'](context)


@pytest.mark.parametrize('limit', [.30, .60, 1.20])
def test_production_numeric_yaml_reaches_template_without_extra_trial_ceiling(tmp_path, monkeypatch, limit):
    monkeypatch.setenv('ROS_DOMAIN_ID', '228')
    monkeypatch.setenv('IGN_PARTITION', 'yaml_production_numeric')
    from launch import LaunchContext
    document = yaml.safe_load((PACKAGE.parents[1] / 'src/sentry_config/test/fixtures/tuning_v2.yaml').read_text())
    document['profiles']['first_trial']['values']['execution']['gate']['max_planar_speed_mps'] = limit
    document['profiles']['first_trial']['values']['navigation']['validation']['controller_axis_speed_mps'] = limit
    path = tmp_path / 'selected.yaml'
    path.write_text(yaml.safe_dump(document))
    setup = runpy.run_path(str(PACKAGE / 'launch/production_sim.launch.py'))['setup']
    context = LaunchContext()
    context.launch_configurations.update(output_dir=str(tmp_path / 'attempt'), robot_radius='.42', config=str(path))
    setup(context)  # Constructs actions only; does not execute a node, PTY or Gazebo.
    from sentry_config.plan import load_bundle
    processes = load_bundle(tmp_path / 'attempt/template').document['processes']
    assert processes['gate']['nodes']['/safety_gate']['max_planar_speed_mps'] == limit
    assert processes['gate']['nodes']['/safety_gate']['startup_inhibit'] is True
    assert processes['controller']['nodes']['/controller_server']['FollowPath.vx_max'] == limit


def test_production_invalid_data_is_checked_before_fixture_creation(tmp_path, monkeypatch):
    monkeypatch.setenv('ROS_DOMAIN_ID', '228')
    monkeypatch.setenv('IGN_PARTITION', 'p3a_policy_before_fixture')
    from launch import LaunchContext
    document = yaml.safe_load((PACKAGE.parents[1] / 'src/sentry_config/test/fixtures/tuning_v2.yaml').read_text())
    document['profiles']['first_trial']['values']['execution']['gate']['max_planar_speed_mps'] = -2.0
    path = tmp_path / 'invalid.yaml'
    path.write_text(yaml.safe_dump(document))
    module = runpy.run_path(str(PACKAGE / 'launch/production_sim.launch.py'))
    def forbidden(*args, **kwargs):
        raise AssertionError('No fixture/business Node may be created before data rejection')
    module['setup'].__globals__['Node'] = forbidden
    context = LaunchContext()
    context.launch_configurations.update(output_dir=str(tmp_path / 'attempt'), robot_radius='.42', config=str(path))
    with pytest.raises(ValueError, match='max_planar_speed_mps'):
        module['setup'](context)
    assert not (tmp_path / 'attempt/template').exists()


def test_production_profile_refuses_default_domain(tmp_path, monkeypatch):
    from launch import LaunchContext
    monkeypatch.delenv('ROS_DOMAIN_ID', raising=False)
    monkeypatch.delenv('IGN_PARTITION', raising=False)
    setup = runpy.run_path(str(PACKAGE/'launch/production_sim.launch.py'))['setup']
    with pytest.raises(ValueError, match='dedicated'):
        setup(LaunchContext())
