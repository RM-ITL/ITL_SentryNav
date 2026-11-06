"""预检不能把缺失证据、旧安装、重复 TF、mock 桥或未激活节点当成通过。"""
import copy
import importlib.util
import json
import math
from pathlib import Path

import pytest
import yaml

path = Path(__file__).parents[1] / 'scripts/check_runtime_readiness.py'
spec = importlib.util.spec_from_file_location('readiness', path)
readiness = importlib.util.module_from_spec(spec)
spec.loader.exec_module(readiness)


def valid_snapshot():
    topics = {}
    frames = {name: frame or '' for name, (_, _, frame) in readiness.COMMON_TOPICS.items()}
    frames.update({'/map': 'map', '/local_costmap/costmap_raw': 'odom',
                   '/global_costmap/costmap_raw': 'map', '/safety_gate/status': '',
                   '/sentry_bridge/status': '', '/sentry_frame_adapter/status': ''})
    for name, frame in frames.items():
        topics[name] = {'数量': 100, '推进次数': 99, '回退次数': 0,
                        '频率': 20.0, '接收年龄': 0.01, '测量年龄': 0.02,
                        '发布者数': 1, 'frame': frame, '合法': True, '健康': True,
                        '连续健康秒': 4.0, '连续可用秒': 4.0,
                        '串口模式': True, '在线': True, '降级': False}
    topics['/safety_gate/status']['诊断'] = 'ok'
    topics['/sentry_frame_adapter/status'].update({
        '源坐标系': 'fake_yaw_base', '目标坐标系': 'big_yaw_link',
        '缺失': False, '重复': False, '过期': False, '诊断': 'fresh'})
    edges = {}
    for edge in readiness.TF_CHAIN:
        edges[edge] = {'来源数': 1, '来源可辨识': True, '合法': True, '年龄': 0.02,
                       '静态': edge not in ('odom->fake_yaw_base', 'fake_yaw_base->big_yaw_link'),
                       '平移': [0.0, 0.0, 0.0], '旋转': [0.0, 0.0, 0.0, 1.0]}
    edges['big_yaw_link->mid360_frame']['平移'] = [0.0, 0.0, 0.16]
    edges['big_yaw_link->mid360_frame']['旋转'] = [math.sqrt(.5), -math.sqrt(.5), 0.0, 0.0]
    params = {
        'terrain_analysis': {'vehicleHeight': 0.65},
        'terrain_analysis_ext': {'vehicleHeight': 0.65, 'localTerrainMapTimeout': 0.3},
        'loam_interface': {'base_frame': 'mid360_imu_ground_frame', 'lidar_frame': 'mid360_imu_level_frame'},
        'safety_gate': {name: True for name in ('enabled', 'require_sensor_health',
            'require_localization_status', 'require_frame_status', 'require_bridge_status', 'require_terrain')},
        'cmd_vel_adapter': {'source_frame': 'fake_yaw_base', 'target_frame': 'big_yaw_link'},
        'controller_server': {'FollowPath.motion_model': 'Omni'},
        'local_costmap/local_costmap': {'robot_base_frame': 'fake_yaw_base', 'robot_radius': .42},
        'global_costmap/global_costmap': {'robot_base_frame': 'fake_yaw_base', 'robot_radius': .42, 'rolling_window': False},
    }
    params['safety_gate'].update(terrain_timeout_s=.3, max_planar_speed_mps=.35, max_angular_speed_radps=0.0)
    params['planner_server'] = {'GridBased.allow_unknown': False}
    params['controller_server'].update({'FollowPath.'+key: value for key, value in
        {'vx_max': .35, 'vx_min': -.35, 'vy_max': .35, 'wz_max': 0.0}.items()})
    for costmap in ('local_costmap', 'global_costmap'):
        source = 'terrain_map_ext' if costmap == 'global_costmap' else 'terrain_map'
        params[costmap+'/'+costmap].update({'footprint': '[]', 'inflation_layer.inflation_radius': .62,
            'inflation_layer.inflate_around_unknown': True,
            'plugins': ['static_layer', 'intensity_voxel_layer', 'inflation_layer'],
            'track_unknown_space': True, 'use_maximum': False,
            'static_layer.enabled': True, 'static_layer.map_topic': '/map',
            'static_layer.map_subscribe_transient_local': True,
            'static_layer.subscribe_to_updates': True, 'static_layer.footprint_clearing_enabled': False,
            'intensity_voxel_layer.combination_method': 1,
            'intensity_voxel_layer.footprint_clearing_enabled': False})
        params[costmap+'/'+costmap].update({'intensity_voxel_layer.'+key: value for key, value in {
            'enabled': True, 'min_obstacle_intensity': .05, 'max_obstacle_intensity': .65,
            'observation_sources': source, source+'.topic': '/'+source, source+'.expected_update_rate': .3,
        }.items()})
    return {'话题': topics, 'TF': edges, '参数': params,
            '速度发布者': {'/cmd_vel_gated': ['cmd_vel_adapter'], '/cmd_vel': ['safety_gate']},
            '生命周期': {name: 3 for name in readiness.NAVIGATION_NODES + ('map_server',)}}


# Fixed test inputs, independent of both today's operating YAML and the
# mutated observed snapshot. Other health-state tests reuse this fixture module.
FROZEN_PARAMETERS = valid_snapshot()['参数']
FROZEN_MOUNT = {'xyz': [0.0, 0.0, 0.16], 'q': [math.sqrt(.5), -math.sqrt(.5), 0.0, 0.0]}
FROZEN_SETTINGS = yaml.safe_load((Path(__file__).parent / 'fixtures/application_test.yaml').read_text())['readiness']
evaluate_policy = readiness.evaluate


def evaluate_fixture(snapshot, *args, **kwargs):
    kwargs.setdefault('expected_parameters', copy.deepcopy(FROZEN_PARAMETERS))
    kwargs.setdefault('settings', copy.deepcopy(FROZEN_SETTINGS))
    kwargs.setdefault('expected_mount', copy.deepcopy(FROZEN_MOUNT))
    return evaluate_policy(snapshot, *args, **kwargs)


# Only this test-loaded script module is adapted; the production policy still
# rejects absent frozen expectations/settings rather than inventing defaults.
readiness.evaluate = evaluate_fixture


def passing(snapshot, radius=.41):
    return all(check['通过'] for check in readiness.evaluate(snapshot, required_radius=radius))


def test_readiness_cannot_derive_expectations_from_observed_parameters():
    with pytest.raises(ValueError, match='requires frozen'):
        evaluate_policy(valid_snapshot(), required_radius=.41)


@pytest.mark.parametrize('limit', [.30, .60, 1.20])
def test_runtime_parameter_match_uses_selected_limit_not_old_trial_constant(limit):
    snapshot = valid_snapshot()
    snapshot['参数']['safety_gate']['max_planar_speed_mps'] = limit
    assert not passing(snapshot)  # still compared to independent old test expectation
    expected = copy.deepcopy(FROZEN_PARAMETERS)
    expected['safety_gate']['max_planar_speed_mps'] = limit
    assert all(row['通过'] for row in evaluate_fixture(
        snapshot, required_radius=.41, expected_parameters=expected))
    snapshot['参数']['safety_gate']['enabled'] = False
    expected['safety_gate']['enabled'] = False
    assert not all(row['通过'] for row in evaluate_fixture(
        snapshot, required_radius=.41, expected_parameters=expected))


@pytest.mark.parametrize('budget,passed', [(.3, False), (.6, True)])
def test_stream_age_is_checked_against_the_frozen_test_budget(budget, passed):
    snapshot = valid_snapshot()
    snapshot['话题']['/terrain_map'].update(接收年龄=.4, 测量年龄=.4)
    settings = copy.deepcopy(FROZEN_SETTINGS)
    settings['topics']['/terrain_map'][1] = budget
    rows = evaluate_fixture(snapshot, required_radius=.41, settings=settings)
    assert all(row['通过'] for row in rows) is passed
    snapshot['话题']['/terrain_map']['合法'] = False
    assert not all(row['通过'] for row in evaluate_fixture(
        snapshot, required_radius=.41, settings=settings))


def test_waiting_for_first_goal_is_not_a_broken_tf_chain():
    snapshot = valid_snapshot()
    snapshot['话题']['/safety_gate/status'].update(健康=False, 降级=True, 诊断='frame:unhealthy')
    snapshot['话题']['/sentry_frame_adapter/status'].update(健康=False, 过期=True, 诊断='cmd_vel_stale')
    assert passing(snapshot)


def test_healthy_gate_and_adapter_pass():
    assert passing(valid_snapshot())


@pytest.mark.parametrize('diagnostic', [
    'frame:no_data', 'cmd_vel_nonfinite', 'terrain_map:unhealthy,terrain_map_ext:unhealthy',
    'frame:unhealthy,terrain_map:stale', 'recovery_hold', 'disabled_bypass:ok', '', 'unknown_fault',
])
def test_gate_fault_is_not_excused_by_waiting_adapter(diagnostic):
    snapshot = valid_snapshot()
    snapshot['话题']['/safety_gate/status'].update(健康=False, 降级=True, 诊断=diagnostic)
    snapshot['话题']['/sentry_frame_adapter/status'].update(健康=False, 过期=True, 诊断='cmd_vel_stale')
    assert not passing(snapshot)


@pytest.mark.parametrize('diagnostic', ['frame:unhealthy', 'cmd_vel_stale'])
def test_only_frame_unhealthy_can_be_explained_by_idle_adapter(diagnostic):
    snapshot = valid_snapshot()
    snapshot['话题']['/safety_gate/status'].update(健康=False, 降级=True, 诊断=diagnostic)
    assert not passing(snapshot), 'adapter 有新命令时门拒绝不能解释成等待 Goal'
    snapshot['话题']['/sentry_frame_adapter/status'].update(健康=False, 过期=True, 诊断='cmd_vel_stale')
    assert passing(snapshot) is (diagnostic == 'frame:unhealthy')


@pytest.mark.parametrize('key,value', [
    ('缺失', True), ('重复', True), ('过期', False), ('健康', True),
    ('源坐标系', 'base_link'), ('目标坐标系', 'odom'), ('诊断', 'tf_stale'),
    ('连续可用秒', .1), ('发布者数', 0), ('测量年龄', .31),
])
def test_idle_text_cannot_override_adapter_structured_faults(key, value):
    snapshot = valid_snapshot()
    snapshot['话题']['/safety_gate/status'].update(健康=False, 降级=True, 诊断='frame:unhealthy')
    snapshot['话题']['/sentry_frame_adapter/status'].update(健康=False, 过期=True, 诊断='cmd_vel_stale')
    snapshot['话题']['/sentry_frame_adapter/status'][key] = value
    assert not passing(snapshot)


def test_missing_adapter_or_recent_gate_fault_is_rejected():
    snapshot = valid_snapshot()
    del snapshot['话题']['/sentry_frame_adapter/status']
    assert not passing(snapshot)
    snapshot = valid_snapshot()
    snapshot['话题']['/safety_gate/status']['连续可用秒'] = .1
    assert not passing(snapshot)


@pytest.mark.parametrize('costmap', ['local_costmap', 'global_costmap'])
@pytest.mark.parametrize('key,value', [
    ('static_layer.enabled', False), ('static_layer.map_topic', '/different_map'),
    ('track_unknown_space', False), ('inflation_layer.inflate_around_unknown', False),
    ('static_layer.footprint_clearing_enabled', True),
    ('intensity_voxel_layer.footprint_clearing_enabled', True),
    ('intensity_voxel_layer.combination_method', 0),
    ('plugins', ['intensity_voxel_layer', 'inflation_layer']),
    ('plugins', ['intensity_voxel_layer', 'static_layer', 'inflation_layer']),
])
def test_both_costmaps_must_enforce_the_same_map_policy(costmap, key, value):
    snapshot = valid_snapshot()
    snapshot['参数'][costmap+'/'+costmap][key] = value
    assert not passing(snapshot)


@pytest.mark.parametrize('topic,key,value', [
    ('/odom', '发布者数', 2), ('/terrain_map', '测量年龄', .31),
    ('/terrain_map_ext', '接收年龄', 1.0), ('/terrain_map_ext', '测量年龄', -.1),
    ('/terrain_map', 'frame', 'camera_init'), ('/odom', '合法', False),
    ('/sensor/mid360/health', '健康', False), ('/localization/status', '连续健康秒', .1),
    ('/sentry_bridge/status', '串口模式', False), ('/sentry_bridge/status', '降级', True),
])
def test_stream_or_bridge_failures_cannot_pass(topic, key, value):
    snapshot = valid_snapshot()
    snapshot['话题'][topic][key] = value
    assert not passing(snapshot)


def test_inactive_and_old_installation_are_rejected():
    snapshot = valid_snapshot()
    snapshot['生命周期']['controller_server'] = 2
    assert not passing(snapshot)
    snapshot = valid_snapshot()
    del snapshot['参数']['safety_gate']['require_terrain']
    assert not passing(snapshot)


def test_an_extra_final_velocity_publisher_is_rejected():
    snapshot = valid_snapshot()
    snapshot['速度发布者']['/cmd_vel'].append('manual_publisher')
    assert not passing(snapshot)


def test_missing_or_insufficient_robot_envelope_is_rejected():
    assert not passing(valid_snapshot(), radius=None)
    assert not passing(valid_snapshot(), radius=.45)


@pytest.mark.parametrize('key,value', [('footprint', '[[0,0],[1,0],[0,1]]'),
    ('inflation_layer.inflation_radius', .25), ('intensity_voxel_layer.terrain_map.topic', '/scan'),
    ('intensity_voxel_layer.min_obstacle_intensity', .1), ('intensity_voxel_layer.enabled', False)])
def test_mismatched_costmap_geometry_or_input_is_rejected(key, value):
    snapshot = valid_snapshot()
    snapshot['参数']['local_costmap/local_costmap'][key] = value
    assert not passing(snapshot)


def test_duplicate_owner_and_reparented_tf_are_rejected():
    snapshot = valid_snapshot()
    snapshot['TF']['odom->fake_yaw_base']['来源数'] = 2
    assert not passing(snapshot)
    snapshot = valid_snapshot()
    snapshot['TF']['map->fake_yaw_base'] = copy.deepcopy(snapshot['TF']['odom->fake_yaw_base'])
    assert not passing(snapshot)


def test_legacy_mount_cannot_silently_pass_the_new_robot_check():
    snapshot = valid_snapshot()
    snapshot['TF']['big_yaw_link->mid360_frame']['平移'] = [0.0, .18, .18]
    assert not passing(snapshot)


def test_nonfinite_evidence_can_still_be_saved_as_a_failed_report():
    snapshot = valid_snapshot()
    snapshot['参数']['safety_gate']['max_planar_speed_mps'] = float('nan')
    checks = readiness.evaluate(snapshot, required_radius=.41)
    assert not all(check['通过'] for check in checks)
    result = json.dumps(readiness.json_safe(checks), ensure_ascii=False, allow_nan=False)
    assert '非有限数' in result


@pytest.mark.parametrize('change,expected', [
    ({}, True), ({'测量年龄': 3600.0}, False), ({'测量年龄': -0.1}, False),
    ({'数量': 1, '推进次数': 0}, False), ({'数量': 20, '推进次数': 0}, False),
    ({'推进次数': 1}, False), ({'回退次数': 1}, False), ({'合法': False}, False),
])
def test_mapping_requires_fresh_advancing_map(change, expected):
    snapshot = valid_snapshot()
    snapshot['话题']['/map'].update(change)
    check = next(row for row in readiness.evaluate(snapshot, mode='mapping')
                 if row['项目'] == '/map')
    assert check['通过'] is expected


def test_missing_map_progress_evidence_fails_closed():
    snapshot = valid_snapshot()
    del snapshot['话题']['/map']['推进次数']
    check = next(row for row in readiness.evaluate(snapshot, mode='mapping')
                 if row['项目'] == '/map')
    assert not check['通过']


def test_navigation_still_accepts_a_valid_latched_static_map():
    snapshot = valid_snapshot()
    snapshot['话题']['/map'].update(数量=1, 推进次数=0, 频率=0.0, 测量年龄=3600.0)
    assert passing(snapshot)


@pytest.mark.parametrize('reason,expected', [('ok', True), ('frame:unhealthy', False),
    ('sensor:unhealthy', False), ('cmd_vel_stale', False), ('disabled_bypass:ok', False)])
def test_startup_hold_only_excuses_the_hold_itself(reason, expected):
    snapshot = valid_snapshot()
    snapshot['参数']['safety_gate']['startup_inhibit'] = True
    snapshot['话题']['/safety_gate/status'].update(
        健康=False, 降级=True, 诊断='startup_inhibit:'+reason)
    assert not passing(snapshot)
    assert all(row['通过'] for row in readiness.evaluate(
        snapshot, required_radius=.41, startup_held=True)) is expected


def test_startup_hold_requires_actual_parameter_and_handles_idle_adapter():
    snapshot = valid_snapshot()
    snapshot['话题']['/sentry_frame_adapter/status'].update(健康=False, 过期=True, 诊断='cmd_vel_stale')
    snapshot['话题']['/safety_gate/status'].update(健康=False, 降级=True, 诊断='startup_inhibit:frame:unhealthy')
    assert not all(row['通过'] for row in readiness.evaluate(
        snapshot, required_radius=.41, startup_held=True))
    snapshot['参数']['safety_gate']['startup_inhibit'] = True
    assert all(row['通过'] for row in readiness.evaluate(
        snapshot, required_radius=.41, startup_held=True))
