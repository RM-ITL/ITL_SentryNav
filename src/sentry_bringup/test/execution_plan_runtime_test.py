"""Installed bundle consumed by real launch/parameter services, held mock only."""
import json
import os
from pathlib import Path
import signal
import shutil
import subprocess
import sys

import pytest
import rclpy
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from rclpy.parameter import parameter_value_to_python
from rcl_interfaces.srv import GetParameters
from ament_index_python.packages import get_package_prefix


@pytest.mark.parametrize('isolated_install', [False, True])
def test_installed_plan_is_the_actual_input_and_bad_overrides_fail(tmp_path, monkeypatch, isolated_install):
    monkeypatch.setenv('ROS_LOCALHOST_ONLY', '1')
    monkeypatch.setenv('ROS_DOMAIN_ID', os.environ.get('SENTRY_PLAN_TEST_DOMAIN', '217'))
    copied_config = None
    if isolated_install:
        # Independent install copy, with no source-tree fallback. Change only
        # copied test configuration, never production modules or installed data.
        prefixes=[]; python=[]
        for name in ('sentry_config','sentry_bringup','sentry_frame_adapter','sentry_bridge'):
            target=tmp_path/'isolated_install'/name
            shutil.copytree(get_package_prefix(name), target, ignore=shutil.ignore_patterns('__pycache__'))
            prefixes.append(str(target))
            if name in ('sentry_config','sentry_bringup'):
                python.append(str(target/'local/lib/python3.10/dist-packages'))
        monkeypatch.setenv('AMENT_PREFIX_PATH',os.pathsep.join(prefixes+[os.environ.get('AMENT_PREFIX_PATH','')]))
        monkeypatch.setenv('PYTHONPATH',os.pathsep.join(python+[os.environ.get('PYTHONPATH','')]))
        copied_config=tmp_path/'isolated_install/sentry_config/share/sentry_config/config/tuning.yaml'
        import yaml
        fixture = Path(__file__).parents[3] / 'src/sentry_config/test/fixtures/tuning_v2.yaml'
        data=yaml.safe_load(fixture.read_text())
        data['defaults']['execution']['adapter']['publish_rate_hz']=37.
        data['defaults']['execution']['gate']['publish_rate_hz']=43.
        data['defaults']['execution']['command_timeout_s']=.15
        copied_config.write_text(yaml.safe_dump(data))
    bundle = tmp_path/'bundle'
    result=subprocess.run([sys.executable,'-m','sentry_bringup.plan_cli','plan','--scope','execution',
                           '--installed','--bench','--output',str(bundle)], capture_output=True,text=True,timeout=15)
    assert result.returncode==0,result.stderr
    report=json.loads(result.stdout)
    expected=report['plan']['processes']
    if copied_config:
        assert expected['adapter']['nodes']['/cmd_vel_adapter']['publish_rate_hz']==37.
        assert expected['gate']['nodes']['/safety_gate']['publish_rate_hz']==43.
        # A second resolution at launch would incorrectly pick these new values.
        data['defaults']['execution']['adapter']['publish_rate_hz']=91.
        data['defaults']['execution']['gate']['publish_rate_hz']=92.
        data['defaults']['execution']['command_timeout_s']=.18
        copied_config.write_text(yaml.safe_dump(data))
    command=['ros2','launch','sentry_bringup','execution_plan_bench.launch.py','bundle:='+str(bundle)]
    # Raw override must fail before any of the required Nodes can be emitted.
    rejected=subprocess.run(command+['mock_serial:=false'],capture_output=True,text=True,timeout=15)
    assert rejected.returncode!=0
    assert 'raw launch overrides' in rejected.stdout+rejected.stderr
    context=Context();node=None;child=None;executor=None
    try:
        rclpy.init(args=[],context=context)
        node=rclpy.create_node('execution_plan_observer',context=context)
        executor=SingleThreadedExecutor(context=context)
        executor.add_node(node)
        with (tmp_path/'launch.log').open('w') as log:
            child=subprocess.Popen(command,stdout=log,stderr=log,start_new_session=True)
        actual={}
        for role,process in expected.items():
            fqn,values=next(iter(process['nodes'].items()))
            client=node.create_client(GetParameters,fqn+'/get_parameters')
            try:
                assert client.wait_for_service(timeout_sec=8), (role,child.poll(),(tmp_path/'launch.log').read_text())
                names=list(values)
                future=client.call_async(GetParameters.Request(names=names))
                executor.spin_until_future_complete(future,timeout_sec=3)
                assert future.done() and future.exception() is None
                observed={name:parameter_value_to_python(value) for name,value in zip(names,future.result().values)}
                assert observed==values
                assert all(type(observed[name]) is type(value) for name,value in values.items())
                actual[fqn]=observed
            finally:node.destroy_client(client)
        assert actual['/safety_gate']['startup_inhibit'] is True
        assert actual['/safety_gate']['enabled'] is True
        assert actual['/safety_gate']['require_bridge_status'] is True
        assert actual['/safety_gate']['require_terrain'] is True
        assert actual['/sentry_bridge']['mock_serial'] is True
        assert actual['/sentry_bridge']['use_serial'] is False
        assert child.poll() is None
        (tmp_path/'observed.json').write_text(json.dumps(actual,indent=2)+'\n')
    finally:
        if child is not None:
            if child.poll() is None:
                os.killpg(child.pid,signal.SIGINT)
                try:child.wait(timeout=8)
                except subprocess.TimeoutExpired:
                    os.killpg(child.pid,signal.SIGKILL);child.wait(timeout=3)
        if executor is not None:executor.shutdown()
        if node is not None:node.destroy_node()
        if context.ok():context.shutdown()
    if copied_config:
        implementation=tmp_path/'isolated_install/sentry_bringup/local/lib/python3.10/dist-packages/sentry_bringup/execution_plan.py'
        implementation.write_text(implementation.read_text()+'\n# Changed after bundle freeze.\n')
        stale=subprocess.run(command,capture_output=True,text=True,timeout=15)
        assert stale.returncode != 0
        assert 'implementation identity changed' in stale.stdout+stale.stderr
