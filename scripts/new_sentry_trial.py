#!/usr/bin/env python3
"""新车首轮平地入口：显式地图与包络，预检期间零速，失败则停止本次启动。"""

import argparse
from datetime import datetime
import json
import math
import os
from pathlib import Path
import re
import signal
import subprocess
import sys
import time

from readiness_summary import failures, format_failures
from workspace_guard import WorkspaceLease

REPO = Path(__file__).resolve().parents[1]
MID360_TAG_FILTERS = ('legacy', 'reject_adhesion', 'strict')
MID360_SELF_FILTERS = ('configured', 'off', 'chassis_520', 'chassis_520_near')
DEFAULT_MID360_SELF_FILTER = 'chassis_520_near'


def validate_map_pair(*args, **kwargs):
    # This is a runtime launcher, not the source CLI. The source map wrapper
    # mutates sys.path and would contaminate installed preparation before its
    # identity check. Defer to the sourced installed library when actually used.
    from sentry_config.map_validation import validate_map_pair as validate
    return validate(*args, **kwargs)


def example_commands():
    # 与真实入口共用选项，保持半径为必须替换的显式输入。
    return [' '.join(['./nav.sh', 'first-trial', mode, '--world', 'trial_YYYYMMDD',
                     '--robot-radius', '<包络加余量的米数>']) for mode in ('mapping', 'navigation')]


def make_plan(mode, world, radius, device, root=REPO, mid360_tag_filter='strict',
              mid360_self_filter=DEFAULT_MID360_SELF_FILTER):
    root = Path(root).resolve()
    map_evidence = None
    if mid360_tag_filter not in MID360_TAG_FILTERS:
        raise ValueError('MID360 质量规则必须为 legacy、reject_adhesion 或 strict')
    if mid360_self_filter not in MID360_SELF_FILTERS:
        raise ValueError('MID360 自车过滤必须为 configured、off、chassis_520 或 chassis_520_near')
    if not re.fullmatch(r'[A-Za-z0-9][A-Za-z0-9_-]*', world):
        raise ValueError('地图名称必须是合法且明确的 stem')
    if not math.isfinite(radius) or radius <= 0.0:
        raise ValueError('半径必须显式提供，且为有限正数（米）')
    if not device.startswith('/dev/') or any(char.isspace() for char in device):
        raise ValueError('串口必须是 /dev/ 下的明确设备路径')
    map_dirs = [root/'src/sentry_localization/maps/reality',
                root/'install/sentry_localization/share/sentry_localization/maps/reality']
    if mode == 'mapping':
        # 未安装的 map_saver 原件也占用名字，避免下次保存时覆盖。
        for directory in [*map_dirs, Path.home()]:
            if any((directory/(world+suffix)).exists() for suffix in ('.yaml', '.pgm', '.posegraph', '.data')):
                raise ValueError('该地图名已有文件，请为本次建图选择新名称')
    else:
        map_file = map_dirs[1]/(world+'.yaml')
        if not map_file.is_file() or not map_file.with_suffix('.pgm').is_file():
            raise ValueError('新地图尚未部署到本仓安装目录，请先检查和部署地图')
        map_evidence = validate_map_pair(map_file, world+'.pgm', source_directory=map_dirs[0])
    settings = {
        'slam': str(mode == 'mapping').lower(), 'world': world, 'mode': 'reality',
        'lidar_mount': 'inverted_520', 'robot_radius': str(radius),
        'mid360_tag_filter': mid360_tag_filter,
        'mid360_self_filter': mid360_self_filter,
        'legacy_nav_validation': 'true', 'localization_mode': 'lio_only',
        'use_static_map': 'true', 'start_terrain_obstacles': 'true',
        'enable_safety_gate': 'true', 'gate_require_bridge': 'true',
        'startup_inhibit': str(mode == 'navigation').lower(),
        'use_serial': str(mode == 'navigation').lower(),
        'mock_serial': str(mode != 'navigation').lower(), 'device_name': device,
        'start_bridge': 'true', 'start_legacy_decision': 'false',
        'use_odin': 'false', 'use_rviz': 'false', 'decision_default_permit': 'false',
    }
    launch = ['ros2', 'launch', 'sentry_bringup', 'competition.launch.py']
    launch += [key+':='+value for key, value in settings.items()]
    readiness = ['ros2', 'run', 'sentry_bringup', 'check_runtime_readiness', '--mode', mode,
                 '--required-radius', str(radius), '--lidar-mount', 'inverted_520']
    if mode == 'navigation':
        readiness.append('--startup-held')
    plan = {'启动': launch, '预检': readiness, '配置': settings}
    if map_evidence is not None:
        plan.update({'地图': map_evidence, '地图源码目录': str(map_dirs[0])})
    return plan


def verify_planned_map(plan):
    """启动前和解除保持前复核同一对文件，防止预检期间替换地图。"""
    if '地图' not in plan:
        return
    checked = validate_map_pair(
        Path(plan['地图']['yaml_path']), plan['配置']['world']+'.pgm',
        source_directory=Path(plan['地图源码目录']))
    if checked != plan['地图']:
        raise ValueError('地图文件在本次预检期间发生变化，停止本次启动并重新检查地图')


def verify_install_prefix(package, prefix):
    """Compare filesystem identities; aliases of the same isolated install are valid."""
    if Path(prefix).resolve() != (REPO/'install'/package).resolve():
        raise RuntimeError(package+' 的 ROS overlay 不是本仓安装前缀，请先按指南重新 source')


def remaining_startup_time(deadline, cancelled=None):
    if cancelled is not None and cancelled():
        raise RuntimeError('解除保持前启动已中断')
    remaining = math.inf if deadline is None else deadline-time.monotonic()
    if remaining <= 0:
        raise RuntimeError('已超过启动预算，停止本次启动')
    return remaining


def ros_guard_and_release(release=False, receipt=None, *, deadline=None, cancelled=None, settings=None):
    """启动前拒绝重复链；解除保持只更新指定节点的参数，并检查服务确认。"""
    import rclpy
    from rclpy.parameter import Parameter
    from rclpy.signals import SignalHandlerOptions
    from rcl_interfaces.srv import SetParametersAtomically, GetParameters
    from ament_index_python.packages import get_package_prefix

    for package in ('sentry_bringup', 'sentry_localization'):
        verify_install_prefix(package, get_package_prefix(package))
    if receipt:
        from sentry_bringup.attempt import record_release

    if settings is None:
        raise ValueError('Frozen startup settings required')
    def budget():
        return min(settings['release_request_timeout_s'], remaining_startup_time(deadline, cancelled))

    if release:
        budget()
    rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
    node = None
    try:
        node = rclpy.create_node('new_sentry_trial_guard')
        if not release:
            guard_deadline = time.monotonic()+min(settings['guard_window_s'], remaining_startup_time(deadline, cancelled))
            while time.monotonic() < guard_deadline:
                rclpy.spin_once(node, timeout_sec=.05)
            occupied = [name for name in ('/livox/lidar', '/livox/imu', '/odom', '/cmd_vel')
                        if node.count_publishers(name) > 0]
            if occupied:
                raise RuntimeError('已有运行链发布 '+', '.join(occupied)+'；请先正常停止旧链，不能重复启动')
            return
        client = node.create_client(SetParametersAtomically, '/safety_gate/set_parameters_atomically')
        if not client.wait_for_service(timeout_sec=budget()):
            raise RuntimeError('安全门参数服务不可达，保持零速')
        budget()
        request = SetParametersAtomically.Request(parameters=[
            Parameter('startup_inhibit', value=False).to_parameter_msg()])
        if receipt:
            record_release(receipt, 'release_requested', deadline=deadline)
        budget()
        future = client.call_async(request)
        rclpy.spin_until_future_complete(node, future, timeout_sec=budget())
        budget()
        response = future.result() if future.done() and future.exception() is None else None
        if response is None or not response.result.successful:
            raise RuntimeError('安全门未确认解除启动保持，本次启动失败')
        if receipt:
            record_release(receipt, 'release_service_succeeded', deadline=deadline)
            read = node.create_client(GetParameters, '/safety_gate/get_parameters')
            if not read.wait_for_service(timeout_sec=budget()):
                raise RuntimeError('保持状态回读不可达')
            budget()
            observed = read.call_async(GetParameters.Request(names=['startup_inhibit']))
            rclpy.spin_until_future_complete(node, observed, timeout_sec=budget())
            budget()
            response = observed.result() if observed.done() and observed.exception() is None else None
            if (response is None or len(response.values) != 1 or response.values[0].type != 1
                    or response.values[0].bool_value is not False):
                raise RuntimeError('解除保持后的参数回读未确认')
            record_release(receipt, 'release_confirmed', deadline=deadline, readback=False)
            budget()
    except Exception as error:
        if release and receipt:
            record_release(receipt, 'release_failed', reason=str(error))
        raise
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.shutdown()


def stop(process, grace_s):
    if process is None:
        return
    if process.poll() is None:
        try:
            os.killpg(process.pid, signal.SIGINT)
        except ProcessLookupError:
            pass
    try:
        process.wait(timeout=grace_s)
    except subprocess.TimeoutExpired:
        os.killpg(process.pid, signal.SIGKILL)
        process.wait()


def run_plan(plan, mode, directory, timeout=None, lease_fd=None):
    application = plan['application']
    settings = application['startup']
    timeout = settings['timeout_s'] if timeout is None else timeout
    def stop_owned(process):
        stop(process, settings['stop_grace_s'])
    stopped = [False]
    handlers = {sig: signal.signal(sig, lambda *_: stopped.__setitem__(0, True))
                for sig in (signal.SIGINT, signal.SIGTERM)}
    child = checker = None
    result = {'配置': plan['配置'], '预检通过': False, '启动保持已解除': False}
    if plan.get('参数来源'):
        result['参数来源'] = plan['参数来源']
    if plan.get('固定计划'):
        result['计划']={'bundle':plan['固定计划'],'receipt':str(directory/'attempt/receipt.json')}
    previous_summary = None
    if '地图' in plan:
        result['地图'] = plan['地图']
    try:
        deadline = time.monotonic()+timeout
        ros_guard_and_release(deadline=deadline, settings=settings)
        verify_planned_map(plan)
        with (directory/'stack.log').open('w') as log:
            child = subprocess.Popen(plan['启动'], stdin=subprocess.DEVNULL,
                                     stdout=log, stderr=log, start_new_session=True,
                                     pass_fds=() if lease_fd is None else (lease_fd,))
        attempts = 0
        while not stopped[0] and time.monotonic() < deadline:
            if child.poll() is not None:
                raise RuntimeError('业务入口提前退出，见 stack.log')
            attempts += 1
            output = directory/f'readiness_{attempts}.json'
            checker_log = directory/f'readiness_{attempts}.log'
            result['最近预检'] = {'JSON': str(output), '日志': str(checker_log)}
            with checker_log.open('w') as log:
                checker = subprocess.Popen(plan['预检']+['--output', str(output)],
                                           stdout=log, stderr=log, start_new_session=True)
            query_deadline = min(deadline, time.monotonic()+settings['readiness_timeout_s'])
            while checker.poll() is None and time.monotonic() < query_deadline and not stopped[0]:
                if child.poll() is not None:
                    raise RuntimeError('预检期间业务入口已退出')
                time.sleep(.1)
            if checker.poll() is None:
                stop_owned(checker)
                summary = '预检采样超时或被中断，未取得通过结果。'
            else:
                try:
                    checked = json.loads(output.read_text())
                    failed = failures(checked)
                    passed = not failed and checker.returncode == 0
                    summary = format_failures(failed) or f'预检进程退出码异常：{checker.returncode}'
                except (OSError, ValueError) as error:
                    raise RuntimeError('预检报告缺失或损坏：'+str(error)+
                                       f'；JSON：{output}；日志：{checker_log}') from error
                if passed:
                    result['预检通过'] = True
                    result['预检证据'] = str(output)
                    break
            # 比较失败内容，不把每轮变化的日志文件名纳入去重键。
            if summary != previous_summary:
                print('尚未通过预检；导航启动保持仍为零速。' if mode == 'navigation' else
                      '建图链尚未通过预检。', flush=True)
                print(summary, flush=True)
                print(f'证据：{output}\n采样日志：{checker_log}\n排障：docs/guide/05-排障手册.md', flush=True)
                previous_summary = summary
        if stopped[0]:
            return 130
        if not result['预检通过']:
            raise RuntimeError('启动预检未通过，停止本次栈；最近证据：'+
                               json.dumps(result.get('最近预检', {}), ensure_ascii=False))
        if mode == 'navigation':
            cancelled = lambda: stopped[0] or child.poll() is not None
            remaining_startup_time(deadline, cancelled)
            verify_planned_map(plan)
            remaining_startup_time(deadline, cancelled)
            if plan.get('固定计划'):
                snapshot=directory/'planned_parameters.json'
                budget=min(settings['capture_timeout_s'], remaining_startup_time(deadline, cancelled))
                command=[sys.executable,'-m','sentry_bringup.plan_cli','capture','--plan',plan['固定计划'],
                         '--receipt',str(directory/'attempt/receipt.json'),'--output',str(snapshot),
                         '--total-timeout',str(budget), '--timeout', str(settings['capture_request_timeout_s'])]
                captured=subprocess.run(command, stdin=subprocess.DEVNULL,
                    timeout=min(budget+settings['capture_exit_grace_s'], remaining_startup_time(deadline, cancelled)))
                if captured.returncode:raise RuntimeError('计划参数采集不完整，保持零速')
                compared=subprocess.run([sys.executable,'-m','sentry_bringup.plan_cli','compare','--plan',plan['固定计划'],
                    '--snapshot',str(snapshot),'--receipt',str(directory/'attempt/receipt.json'),'--output',str(directory/'parameter_compare.json')],
                    stdout=subprocess.DEVNULL, timeout=min(settings['compare_timeout_s'], remaining_startup_time(deadline, cancelled)))
                if compared.returncode:raise RuntimeError('计划参数/运行身份核对失败，保持零速')
                remaining=remaining_startup_time(deadline, cancelled)
                if remaining < application['readiness']['sample_window_s']:
                    raise RuntimeError('参数核对后没有足够预算重新确认健康，保持零速')
                fresh=directory/'readiness_after_parameters.json'
                with (directory/'readiness_after_parameters.log').open('w') as fresh_log:
                    checker=subprocess.Popen(plan['预检']+['--output',str(fresh)],
                        stdout=fresh_log,stderr=fresh_log,start_new_session=True)
                    try:checker.wait(timeout=min(settings['readiness_timeout_s'],remaining))
                    except subprocess.TimeoutExpired:
                        stop_owned(checker)
                        raise RuntimeError('参数核对后的健康复核超时，保持零速')
                remaining_startup_time(deadline, cancelled)
                if checker.returncode or failures(json.loads(fresh.read_text())):
                    raise RuntimeError('参数核对后健康预检未通过，保持零速')
                verify_planned_map(plan)
            remaining_startup_time(deadline, cancelled)
            ros_guard_and_release(release=True,
                receipt=directory/'attempt/receipt.json' if plan.get('固定计划') else None,
                deadline=deadline, cancelled=cancelled, settings=settings)
            result['启动保持已解除'] = True
        print('预检通过。'+('安全门已解除启动保持，可按现场顺序操作。' if mode == 'navigation'
                          else '建图链持续更新，可按现场诊断顺序采集。'), flush=True)
        print('lio_only 仍要求复现建图起点、车体朝向与云台零位。', flush=True)
        (directory/'trial.json').write_text(json.dumps(result, ensure_ascii=False, indent=2)+'\n')
        while child.poll() is None and not stopped[0]:
            time.sleep(.1)
        return 0 if stopped[0] else (child.returncode or 1)
    except (OSError, ValueError, RuntimeError, subprocess.SubprocessError) as error:
        result['错误'] = str(error)
        print('新车启动失败：'+str(error), flush=True)
        return 1
    finally:
        stop_owned(checker)
        stop_owned(child)
        if result.get('计划'):
            receipt=Path(result['计划']['receipt'])
            if receipt.exists():
                result['计划']['run_id']=json.loads(receipt.read_text()).get('run_id')
        for sig, handler in handlers.items():
            signal.signal(sig, handler)
        (directory/'trial.json').write_text(json.dumps(result, ensure_ascii=False, indent=2)+'\n')


def main():
    if sys.argv[1:] == ['--examples']:
        print('首轮入口示例（先完成本地指南要求的车辆与传感器检查）：')
        print('\n'.join(example_commands()))
        return 0
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('mode', choices=('mapping', 'navigation'))
    parser.add_argument('--world', help='地图 stem；未给出时取所选 application YAML 请求')
    parser.add_argument('--robot-radius', type=float, help='显式包络半径，米；可在 application YAML 中配置')
    parser.add_argument('--device', help='导航串口设备；覆盖 YAML 请求时记录最终值')
    parser.add_argument('--config', type=Path, help='显式 tuning.yaml 数据；由安装态编译器冻结，不读取源码解析器')
    parser.add_argument('--mid360-tag-filter', choices=MID360_TAG_FILTERS, default=None,
                        help='MID360 质量规则；默认 strict，legacy 恢复旧规则；切换须重启本次栈')
    parser.add_argument('--mid360-self-filter', choices=MID360_SELF_FILTERS, default=None,
                        help='自车过滤；默认 chassis_520_near（半径0.55m、雷达坐标z=0.310..0.520m，圈内低矮真实物也会被删）；chassis_520 切回同高度带、半径0.361m；off 关闭；切换须重启')
    parser.add_argument('--startup-timeout', type=float, default=None, help='显式覆盖本次 YAML 启动预算（秒）')
    parser.add_argument('--dry-run', action='store_true', help='只校验和显示配置，不连接设备')
    args = parser.parse_args()
    if args.dry_run:
        try:
            compiled = compile_installed_plan(args)
            plan = plan_from_compiled(compiled, args.mode)
            plan['运行计划'] = compiled
        except (OSError, ValueError, RuntimeError, subprocess.TimeoutExpired) as error:
            print('计划编译失败：' + str(error), file=sys.stderr)
            return 1
        plan['参数来源'] = compiled.get('configuration', {})
        plan['启动'] = ['ros2', 'launch', 'sentry_bringup', 'planned_entry.launch.py',
                        'bundle:=<dry-run未物化>', 'attempt_dir:=<实际启动时创建>']
        print(json.dumps(plan, ensure_ascii=False, indent=2))
        return 0
    try:
        with WorkspaceLease(REPO) as lease:
            return execute_plan(args, None, lease.fd)
    except (OSError, ValueError, RuntimeError) as error:
        print('新车启动拒绝：' + str(error), file=sys.stderr)
        return 1


def execute_plan(args, plan, lease_fd):
    # Hold the shared lease from installed-plan compilation through stack cleanup.
    directory = REPO/'outputs/first_trials'/datetime.now().strftime('%Y%m%d_%H%M%S_%f')
    directory.mkdir(parents=True)
    try:
        compiled=compile_installed_plan(args,directory/'bundle')
        plan=plan_from_compiled(compiled, args.mode)
        plan['预检'] += ['--bundle', str(directory/'bundle')]
    except (OSError,ValueError,RuntimeError,subprocess.TimeoutExpired) as error:
        (directory/'plan_failure.json').write_text(json.dumps({'error':str(error)},ensure_ascii=False))
        print('计划编译失败：'+str(error),file=sys.stderr)
        return 1
    if compiled['support']!='executable':
        (directory/'plan_failure.json').write_text(json.dumps(compiled,ensure_ascii=False,indent=2))
        print('首轮运行计划不满足可执行契约，见 '+str(directory/'plan_failure.json'),file=sys.stderr)
        return 1
    plan['参数来源'] = compiled.get('configuration', {})
    plan['固定计划']=str(directory/'bundle')
    plan['启动']=['ros2','launch','sentry_bringup','planned_entry.launch.py',
                 'bundle:='+plan['固定计划'],'attempt_dir:='+str(directory/'attempt')]
    settings = plan['配置']
    print(f'模式：{args.mode}；安装：{settings["lidar_mount"]}；地图：{settings["world"]}；半径：{settings["robot_radius"]} m', flush=True)
    print('MID360 质量规则：'+settings['mid360_tag_filter']+'（抽样前筛选）', flush=True)
    print('MID360 自车过滤：'+settings['mid360_self_filter']+'（体素前几何过滤）', flush=True)
    print(f'串口：{settings["device_name"]}（mock={settings["mock_serial"]}）；时钟：实机；启动保持：{settings["startup_inhibit"]}', flush=True)
    print('本次启动记录：'+str(directory), flush=True)
    return run_plan(plan, args.mode, directory, lease_fd=lease_fd)


def plan_from_compiled(compiled, mode):
    request = compiled['plan']['request']
    plan = make_plan(mode, request['world'], request['robot_radius'], request['device'],
                     mid360_tag_filter=request['tag_filter'], mid360_self_filter=request['self_filter'])
    plan['application'] = compiled['application']
    return plan


def compile_installed_plan(args, output=None):
    from sentry_config.application import prepare_report
    config = args.config if getattr(args, 'config', None) is not None else REPO/'config/tuning.yaml'
    request = {'entry': 'first_trial/' + args.mode}
    for field, target in (('world','world'), ('robot_radius','robot_radius'), ('device','device'),
                          ('mid360_tag_filter','tag_filter'), ('mid360_self_filter','self_filter'),
                          ('startup_timeout','startup_timeout_s')):
        value = getattr(args, field, None)
        if value is not None:
            request[target] = value
    return prepare_report(request, config_file=config, output=output)


if __name__ == '__main__':
    raise SystemExit(main())
