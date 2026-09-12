"""通过真实 launch 子进程验证退出码为零仍不得掩盖必需节点死亡。"""

from pathlib import Path
import sys
import time

import pytest
from launch import LaunchDescription
from launch.actions import ExecuteProcess

REPO = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(REPO/'scripts'))
from launch_smoke import Contract, business_nodes, installed_launch, run_launch


@pytest.mark.parametrize('code', [0, 1])
def test_required_process_early_exit_fails_even_if_launcher_succeeds(code):
    description = LaunchDescription([ExecuteProcess(cmd=[sys.executable, '-c', f'raise SystemExit({code})'], name='required')])
    contract = Contract(['required'])
    run_launch(description, contract, .4)
    result = contract.finish()
    assert not result['passed']
    assert any('提前退出' in message for message in result['errors'])


@pytest.mark.parametrize('case', ['missing_process', 'missing_state', 'frozen_state', 'normal'])
def test_live_process_alone_does_not_make_smoke_pass(case):
    description = LaunchDescription([ExecuteProcess(cmd=[sys.executable, '-c',
        'import time; time.sleep(20)'], name='required')])
    contract = Contract(['required', 'missing'] if case == 'missing_process' else ['required'], ['/state'])
    def spin():
        if case != 'missing_state':
            contract.observe('/state', 1 if case == 'frozen_state' else time.monotonic_ns())
    run_launch(description, contract, .4, spin)
    result = contract.finish()
    assert result['passed'] is (case == 'normal'), result


def test_two_named_lifecycle_managers_may_share_an_executable():
    processes = [ExecuteProcess(cmd=[sys.executable, '-c', 'import time; time.sleep(20)'], name=name)
                 for name in ('required', 'lifecycle_manager', 'lifecycle_manager')]
    contract = Contract(['required'])
    run_launch(LaunchDescription(processes), contract, .4)
    assert contract.finish()['passed']
    assert len(contract.started['lifecycle_manager']) == 2


@pytest.mark.parametrize('case', ['current', 'stale_install', 'other_overlay'])
def test_hardware_exclusion_cannot_be_silently_ignored_by_old_install(tmp_path, monkeypatch, case):
    import ament_index_python.packages
    share = tmp_path/'install/sentry_bringup/share/sentry_bringup'
    source = tmp_path/'src/sentry_bringup/launch/competition.launch.py'
    installed = share/'launch/competition.launch.py'
    source.parent.mkdir(parents=True); installed.parent.mkdir(parents=True)
    source.write_text('current hardware exclusion\n')
    installed.write_text('old entry\n' if case == 'stale_install' else source.read_text())
    monkeypatch.setattr(ament_index_python.packages, 'get_package_share_directory',
                        lambda _: str(tmp_path/'other') if case == 'other_overlay' else str(share))
    if case == 'current':
        assert installed_launch('competition.launch.py', tmp_path) == installed
    else:
        with pytest.raises(RuntimeError):
            installed_launch('competition.launch.py', tmp_path)


def test_discovery_daemon_is_not_a_running_business_stack():
    names = ['itl_launch_smoke_observer', '_ros2cli_daemon_223_f75323']
    assert not business_nodes(names)
    assert business_nodes(names+['sentry_bridge', 'controller_server']) == {'sentry_bridge', 'controller_server'}
