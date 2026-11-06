"""P2 CLI output and frozen native source lookup; no ROS initialization or Node emission."""
import json
from pathlib import Path
import shutil
import sys

import pytest

ROOT = Path(__file__).parents[3]
sys.path[:0] = [str(ROOT / 'src/sentry_config'), str(ROOT / 'src/sentry_bringup')]
from sentry_bringup.entry import compile_entry
from sentry_bringup.plan_cli import main
from sentry_config.inspection import parameter_report
from sentry_config.plan import materialize, load_bundle


@pytest.fixture
def workspace(tmp_path):
    root = tmp_path / 'workspace'
    shutil.copytree(ROOT / 'config', root / 'config')
    for package, folders in {
        'sentry_localization': ['config'], 'sentry_description': ['urdf'],
        'sentry_sensor_pipeline': ['config'],
        'sisyphus_nav': ['config', 'config_sources', 'behavior_trees'],
        'sentry_bringup': ['launch'],
    }.items():
        for folder in folders:
            shutil.copytree(ROOT / 'src' / package / folder, root / 'src' / package / folder,
                            ignore=shutil.ignore_patterns('__pycache__'))
    (tmp_path / 'trial_cli.pgm').write_bytes(b'P5\n10 10\n255\n' + bytes([254]) * 100)
    (tmp_path / 'trial_cli.yaml').write_text(
        'image: trial_cli.pgm\nresolution: 0.1\norigin: [0.0, 0.0, 0.0]\n'
        'negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n')
    return root


def navigation(workspace):
    return compile_entry(dict(entry='first_trial/navigation', world='trial_cli', robot_radius=.42,
                              map=str(workspace.parent / 'trial_cli.yaml')), workspace=workspace)


def test_plan_and_explain_keep_default_json_and_have_opt_in_text(tmp_path, capsys):
    bundle = tmp_path / 'bundle'
    base = ['plan', '--workspace', str(ROOT), '--entry', 'standalone_frame']
    assert main(base + ['--output', str(bundle)]) == 0
    default = json.loads(capsys.readouterr().out)
    assert main(base + ['--json']) == 0
    assert json.loads(capsys.readouterr().out) == default
    assert main(base + ['--format', 'json']) == 0
    assert json.loads(capsys.readouterr().out) == default
    assert main(['explain', '--plan', str(bundle)]) == 0
    assert json.loads(capsys.readouterr().out) == default
    assert main(['explain', '--plan', str(bundle), '--format', 'text']) == 0
    assert '未观察' in capsys.readouterr().out


def test_numeric_changes_have_no_obsolete_policy_conflicts_in_text_or_json(workspace, capsys):
    path = workspace / 'config/profiles/first_trial.yaml'
    path.write_text(path.read_text().replace('0.35', '0.30'))
    command = ['plan', '--workspace', str(workspace), '--entry', 'first_trial/navigation',
               '--world', 'trial_cli', '--robot-radius', '0.42',
               '--map', str(workspace.parent / 'trial_cli.yaml')]
    assert main(command + ['--format', 'text']) == 0  # Preserve inspection success semantics.
    text = capsys.readouterr().out
    assert '冲突:' not in text and 'policy_not_supported' not in text
    assert 'source_preview' in text
    assert main(command) == 0
    report = json.loads(capsys.readouterr().out)
    assert report['policy']['status'] == 'supported'
    assert report['plan']['processes']['gate']['nodes']['/safety_gate']['max_planar_speed_mps'] == .30


def test_native_origin_and_comment_are_frozen_not_reread(workspace, tmp_path, capsys):
    path = workspace / 'config/control/controller.yaml'
    path.write_text(path.read_text().replace('      temperature: 0.3',
                                            '      # frozen native explanation\n      temperature: 0.3'))
    plan = navigation(workspace)
    bundle = materialize(plan, tmp_path / 'bundle')
    path.write_text(path.read_text().replace('frozen native explanation', 'today is not history'))
    command = ['explain', '--plan', str(bundle), '--role', 'controller', '--node', '/controller_server',
               '--parameter', 'FollowPath.temperature']
    assert main(command + ['--format', 'text']) == 0
    text = capsys.readouterr().out
    assert 'frozen native explanation' in text and 'today is not history' not in text
    assert 'config/control/controller.yaml' in text
    assert '固定产物（勿编辑）' in text
    assert main(command) == 0
    selected = json.loads(capsys.readouterr().out)['parameter']
    assert selected['value'] == .3 and selected['runtime_observed'] is False
    assert selected['maintenance_sources'][0]['sha256']


@pytest.mark.parametrize('role,node,key,source', [
    ('point_lio', '/point_lio', 'filter_size_surf', 'point_lio_mid360.yaml'),
    ('point_lio', '/point_lio', 'preprocess.self_filter_cylinders', 'self_filter_chassis_520_near.yaml'),
    ('terrain', '/terrain_analysis', 'decayTime', 'perception/terrain.yaml'),
    ('controller', '/local_costmap/local_costmap', 'inflation_layer.inflation_radius', 'perception/inflation.yaml'),
])
def test_representative_native_tasks_have_maintenance_sources(workspace, role, node, key, source):
    report = parameter_report(navigation(workspace), role, node, key)
    assert any(source in row['file'] for row in report['maintenance_sources'])
    assert report['runtime_observed'] is False


def test_mapping_terrain_points_to_fragments_not_generated_output(workspace):
    plan = compile_entry(dict(entry='first_trial/mapping', world='trial_cli', robot_radius=.42), workspace=workspace)
    selected = parameter_report(plan, 'terrain', '/terrain_analysis', 'scanVoxelSize')
    assert selected['maintenance_sources'][0]['file'].endswith('perception/terrain.yaml')
    assert not any('mapping_terrain.yaml' in row['file'] for row in selected['maintenance_sources'])


def test_inactive_inputs_and_disabled_gicp_are_not_reported_as_live(workspace, tmp_path, capsys):
    plan = navigation(workspace)
    selected = parameter_report(plan, 'controller', '/controller_server', 'general_goal_checker.xy_goal_tolerance')
    assert selected['status'] == 'inactive_input' and selected['inactive_reason'] == 'inactive_goal_checker_plugin'
    bundle = materialize(plan, tmp_path / 'bundle')
    assert main(['explain', '--plan', str(bundle), '--format', 'text']) == 0
    text = capsys.readouterr().out
    assert 'small_gicp_relocalization' in text and 'lio_only' in text and '未消费' in text


@pytest.mark.parametrize('tail', [
    ['--role', 'controller'], ['--node', '/controller_server', '--parameter', 'x'],
    ['--workspace', '/tmp/source'], ['--installed'], ['--config', '/tmp/config'],
    ['--set', 'execution.command_timeout_s=0.3'], ['--json', '--format', 'text'],
])
def test_explain_conflicting_inputs_are_usage_errors(tail, capsys):
    with pytest.raises(SystemExit) as caught:
        main(['explain', '--plan', '/no/bundle', *tail])
    assert caught.value.code == 2 and not capsys.readouterr().out


def test_unknown_native_key_is_input_error(tmp_path, capsys):
    plan = compile_entry(dict(entry='standalone_frame'), workspace=ROOT)
    bundle = materialize(plan, tmp_path / 'bundle')
    assert main(['explain', '--plan', str(bundle), '--role', 'gate', '--node', '/safety_gate',
                 '--parameter', 'does_not_exist']) == 1
    captured = capsys.readouterr()
    assert not captured.out and 'Unknown parameter' in captured.err
    assert load_bundle(bundle).semantic_sha256 == plan.semantic_sha256


@pytest.mark.parametrize('role,node,key,source', [
    ('projection', '/mapping_pointcloud_to_laserscan', 'min_height', 'config/localization/mapping/projection.yaml'),
    ('slam', '/slam_toolbox', 'resolution', 'config/localization/mapping/slam_toolbox.yaml'),
    ('scan_gate', '/mapping_scan_gate', 'min_valid_ranges', 'config/localization/mapping/scan_gate.yaml'),
])
def test_mapping_sources_are_real_root_edit_locations(workspace, role, node, key, source):
    plan = compile_entry(dict(entry='first_trial/mapping', world='trial_cli', robot_radius=.42), workspace=workspace)
    report = parameter_report(plan, role, node, key)
    assert report['maintenance_sources'][0]['file'] == source
    assert report['maintenance_sources'][0]['line'] > 0


def test_simulation_sources_trace_common_differences_and_shared_timeout():
    plan = compile_entry(dict(entry='simulation', robot_radius=.42), workspace=ROOT)
    for role, node, key, source in (
            ('sim_executor', '/sim_chassis_executor', 'joint_timeout_s', 'config/control/simulation/executor.yaml'),
            ('sim_executor', '/sim_chassis_executor', 'input_timeout_s', 'config/profiles/standalone_frame.yaml'),
            ('point_lio', '/point_lio', 'filter_size_surf', 'config/localization/point_lio_mid360.yaml'),
            ('point_lio', '/point_lio', 'mapping.acc_norm', 'config/profiles/localization/point_lio_simulation.yaml')):
        report = parameter_report(plan, role, node, key)
        assert any(row['file'] == source and row['line'] > 0 and row['sha256']
                   for row in report['maintenance_sources']), report
