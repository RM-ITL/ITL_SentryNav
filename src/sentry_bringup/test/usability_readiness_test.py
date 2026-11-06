"""首轮失败信息可定位，坏 JSON/矛盾报告不能解除启动保持。"""

import json
import os
from pathlib import Path
import subprocess
import sys

import pytest
import yaml

REPO = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(REPO/'scripts'))
import new_sentry_trial as trial
from readiness_summary import failures, format_failures


def test_failure_summary_shows_actual_required_and_only_failed_items():
    report = {'软件预检通过': False, '检查': [
        {'项目': '地图新鲜度', '通过': False, '详情': {'实际': 8.1, '要求': '<=2.5 s'}},
        {'项目': '串口', '通过': True, '详情': 'fresh'}]}
    summary = format_failures(failures(report))
    assert '地图新鲜度' in summary and '8.1' in summary and '<=2.5 s' in summary
    assert '串口' not in summary


@pytest.mark.parametrize('payload', ['[]', '{}', 'broken', '{"软件预检通过":true}',
    json.dumps({'软件预检通过': True, '检查': [{'项目': '坏输入', '通过': False, '详情': 'missing'}]})])
def test_malformed_reports_never_release_startup_hold(tmp_path, monkeypatch, capsys, payload):
    binary = tmp_path/'bin'; binary.mkdir()
    executable = binary/'ros2'
    executable.write_text('''#!/usr/bin/env python3
import os,signal,sys,time
from pathlib import Path
if sys.argv[1] == 'launch':
    signal.signal(signal.SIGINT, lambda *_: sys.exit(0))
    while True: time.sleep(.02)
else:
    Path(sys.argv[sys.argv.index('--output')+1]).write_text(os.environ['READINESS_TEST_PAYLOAD'])
''')
    executable.chmod(0o755)
    monkeypatch.setenv('PATH', str(binary)+os.pathsep+os.environ['PATH'])
    monkeypatch.setenv('READINESS_TEST_PAYLOAD', payload)
    guards = []
    monkeypatch.setattr(trial, 'ros_guard_and_release', lambda release=False, **_: guards.append(release))
    application = yaml.safe_load((Path(__file__).parent / 'fixtures/application_test.yaml').read_text())
    plan = {'配置': {}, '启动': ['ros2', 'launch'], '预检': ['ros2', 'run'], 'application': application}
    assert trial.run_plan(plan, 'navigation', tmp_path, .35) == 1
    assert guards == [False]
    report = json.loads((tmp_path/'trial.json').read_text())
    assert not report['启动保持已解除']
    assert '预检报告缺失或损坏' in capsys.readouterr().out


def test_help_examples_expand_to_the_real_first_trial_configuration(tmp_path):
    import shlex
    for command in trial.example_commands():
        arguments = shlex.split(command)
        mode = arguments[2]
        world = arguments[arguments.index('--world')+1]
        if mode == 'mapping':
            plan = trial.make_plan(mode, world, .42, '/dev/gimbal', tmp_path)
            assert plan['配置']['lidar_mount'] == 'inverted_520'
            assert plan['配置']['legacy_nav_validation'] == 'true'
        assert '--robot-radius' in arguments
        assert 'competition.launch.py' not in arguments


def test_doctor_runtime_only_forwards_to_existing_readonly_checker(tmp_path, monkeypatch):
    binary = tmp_path/'bin'; binary.mkdir()
    executable = binary/'ros2'
    executable.write_text('#!/bin/bash\nprintf "%s\\n" "$@"\nexit 23\n')
    executable.chmod(0o755)
    monkeypatch.setenv('PATH', str(binary)+os.pathsep+os.environ['PATH'])
    result = subprocess.run([sys.executable, str(REPO/'scripts/nav_doctor.py'), '--runtime',
        '--bundle', str(tmp_path/'bundle'), '--mode', 'mapping', '--duration', '5'], text=True, capture_output=True)
    assert result.returncode == 23
    assert result.stdout.splitlines() == ['run', 'sentry_bringup', 'check_runtime_readiness',
                                         '--bundle', str(tmp_path/'bundle'),
                                         '--mode', 'mapping', '--duration', '5.0']


def test_doctor_runtime_without_frozen_bundle_refuses_before_ros(tmp_path, monkeypatch):
    monkeypatch.setenv('PATH', str(tmp_path))
    result = subprocess.run([sys.executable, str(REPO/'scripts/nav_doctor.py'), '--runtime'],
                            text=True, capture_output=True)
    assert result.returncode == 2
    assert '--runtime requires --bundle' in result.stderr
