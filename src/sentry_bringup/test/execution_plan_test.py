"""Execution fragment invariants, independent launch baseline and CLI errors."""
import copy
import importlib.util
import json
from pathlib import Path
import subprocess
import sys

import pytest
from launch import LaunchContext
from launch.actions import DeclareLaunchArgument
from launch_ros.actions import Node
from launch_ros.utilities import evaluate_parameters

ROOT=Path(__file__).parents[3]
sys.path.insert(0,str(ROOT/'src/sentry_config'))
sys.path.insert(0,str(ROOT/'src/sentry_bringup'))
from sentry_config.plan import RunPlan, materialize
from sentry_bringup.execution_plan import compile_execution, validate_execution, policy_report, ROLES


def preview(**kwargs): return compile_execution(config_root=ROOT/'config', **kwargs)


def test_independent_first_trial_numeric_baseline_and_partial_coverage():
    plan=preview();data=plan.document
    adapter=data['processes']['adapter']['nodes']['/cmd_vel_adapter']
    assert adapter == dict(use_sim_time=False,source_frame='fake_yaw_base',target_frame='big_yaw_link',
                          cmd_vel_timeout_s=.2,spin_timeout_s=.2,tf_timeout_s=.5,publish_rate_hz=50.)
    gate=data['processes']['gate']['nodes']['/safety_gate']
    assert gate['max_planar_speed_mps']==.35 and gate['max_angular_speed_radps']==0.
    assert gate['startup_inhibit'] is True and gate['publish_rate_hz']==50.
    assert gate['health_timeout_s']==1. and gate['recovery_hold_s']==.5
    assert data['processes']['bridge']['nodes']['/sentry_bridge']['cmd_vel_timeout_s']==.2
    assert 'controller' in data['unresolved'] and 'resources' in data['unresolved']
    assert policy_report(plan)['whole_entry_ready'] is False


def test_distinct_frequencies_timeout_trace_and_fixed_values():
    plan=preview(overrides={'execution.adapter.publish_rate_hz':37.,'execution.gate.publish_rate_hz':43.,
                            'execution.command_timeout_s':.15})
    for role, rate in [('adapter',37.),('gate',43.)]:
        p=plan.document['processes'][role];fqn=ROLES[role][2]
        assert p['nodes'][fqn]['publish_rate_hz']==rate
        assert p['nodes'][fqn]['cmd_vel_timeout_s']==.15
        assert p['provenance'][fqn]['publish_rate_hz']['history'][-1]['layer']=='override'
    assert plan.document['processes']['bridge']['nodes']['/sentry_bridge']['cmd_vel_timeout_s']==.15


@pytest.mark.parametrize('limit', [.30, .60, 1.20])
def test_new_execution_scope_uses_yaml_values_not_historical_trial_limits(limit):
    plan = preview(bench=True, overrides={
        'execution.gate.max_planar_speed_mps': limit,
        'execution.gate.max_angular_speed_radps': .8,
        'execution.gate.terrain_timeout_s': .7,
        'navigation.validation.controller_axis_speed_mps': limit + .2,
    })
    assert plan.document['scope'] == 'execution@2'
    gate = plan.document['processes']['gate']['nodes']['/safety_gate']
    assert gate['max_planar_speed_mps'] == limit
    assert gate['max_angular_speed_radps'] == .8
    assert gate['terrain_timeout_s'] == .7
    report = policy_report(plan)
    assert report['status'] == 'supported_in_scope'
    assert report['whole_entry_ready'] is False
    assert all(row['supported'] for row in report['checks'])
    validate_execution(plan, bench=True)


def test_frozen_execution_v1_keeps_its_historical_policy_and_is_not_recompiled():
    from sentry_config.plan import load_bundle

    old = load_bundle(Path(__file__).parent / 'fixtures/execution_v1_bench', allow_relocated=True)
    assert old.document['scope'] == 'execution@1'
    validate_execution(old, bench=True)
    assert policy_report(old)['status'] == 'supported_in_scope'
    changed = old.document
    changed['processes']['gate']['nodes']['/safety_gate']['max_planar_speed_mps'] = .6
    # The old policy is an interpreter of old evidence, not a current compiler gate.
    assert policy_report(RunPlan(changed))['status'] == 'policy_not_supported'
    assert old.document['processes']['gate']['nodes']['/safety_gate']['max_planar_speed_mps'] == .35


@pytest.mark.parametrize('mutation', ['missing_role','wrong_executable','raw_arguments','remap','full_coverage'])
def test_unsupported_fragment_never_emits(mutation):
    data=preview().document
    if mutation=='missing_role':del data['processes']['gate']
    elif mutation=='wrong_executable':data['processes']['bridge']['executable']='other'
    elif mutation=='raw_arguments':data['processes']['bridge']['arguments']=['--ros-args','-p','mock_serial:=false']
    elif mutation=='remap':data['processes']['gate']['remappings'][0][1]='/cmd_vel'
    else:data['unresolved']=[]
    with pytest.raises(ValueError):validate_execution(RunPlan(data))


def test_source_preview_cannot_be_executed_and_real_plan_cannot_use_bench():
    with pytest.raises(ValueError,match='preview'):validate_execution(preview(bench=True),installed=True,bench=True)
    with pytest.raises(ValueError,match='mock'):validate_execution(preview(),bench=True)


@pytest.mark.parametrize('role', ['adapter','gate','bridge'])
def test_existing_leaf_launch_uses_same_binding_with_old_defaults(role):
    package,_,fqn=ROLES[role]
    name={'adapter':'cmd_vel_adapter','gate':'safety_gate','bridge':'sentry_bridge'}[role]
    path=ROOT/'src'/package/'launch'/(name+'.launch.py')
    spec=importlib.util.spec_from_file_location(name,path);module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
    description=module.generate_launch_description();context=LaunchContext()
    for action in description.entities:
        if isinstance(action,DeclareLaunchArgument):action.execute(context)
    node,=[a for a in description.entities if isinstance(a,Node)]
    result=evaluate_parameters(context,node._Node__parameters)[0]
    # Existing independent leaf launches keep 0.5 s; bridge keeps 0.2 s.
    assert result['cmd_vel_timeout_s']==(.2 if role=='bridge' else .5)
    if role=='gate':
        assert result['startup_inhibit'] is False and result['require_terrain'] is False
        assert result['require_bridge_status'] is False
    elif role=='bridge':assert result['use_serial'] is False and result['mock_serial'] is True


def test_plan_cli_is_offline_and_explain_checks_artifacts(tmp_path):
    command=[sys.executable,str(ROOT/'scripts/params.py')]
    result=subprocess.run(command+['plan','--scope','execution','--bench','--output',str(tmp_path/'bundle')],
                          capture_output=True,text=True,timeout=10)
    assert result.returncode==0,result.stderr
    report=json.loads(result.stdout)
    assert report['support']=='inspect_only_entry'
    assert report['plan']['mode']=='source_preview'
    assert subprocess.run(command+['explain','--plan',str(tmp_path/'bundle')],capture_output=True,timeout=10).returncode==0
    (tmp_path/'bundle/parameters/bridge.yaml').write_text('tampered')
    assert subprocess.run(command+['explain','--plan',str(tmp_path/'bundle')],capture_output=True,timeout=10).returncode!=0
