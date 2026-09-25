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

from map_validation import validate_map_pair
from readiness_summary import failures, format_failures

REPO = Path(__file__).resolve().parents[1]
MID360_TAG_FILTERS = ('legacy', 'reject_adhesion', 'strict')
MID360_SELF_FILTERS = ('configured', 'off', 'chassis_520')


def example_commands():
    # 与真实入口共用选项，保持半径为必须替换的显式输入。
    return [' '.join(['./nav.sh', 'first-trial', mode, '--world', 'trial_YYYYMMDD',
                     '--robot-radius', '<包络加余量的米数>']) for mode in ('mapping', 'navigation')]


def make_plan(mode, world, radius, device, root=REPO, mid360_tag_filter='strict',
              mid360_self_filter='chassis_520', terrain_validity_mode='legacy'):
    if terrain_validity_mode not in ('legacy', 'strict'):
        raise ValueError('terrain_validity_mode 必须是 legacy 或 strict')
    root = Path(root).resolve()
    map_evidence = None
    if mid360_tag_filter not in MID360_TAG_FILTERS:
        raise ValueError('MID360 质量规则必须为 legacy、reject_adhesion 或 strict')
    if mid360_self_filter not in MID360_SELF_FILTERS:
        raise ValueError('MID360 自车过滤必须为 configured、off 或 chassis_520')
    if not re.fullmatch(r'trial_[A-Za-z0-9][A-Za-z0-9_-]*', world):
        raise ValueError('新车地图必须使用新的 trial_ 前缀名称，不能复用通用默认图')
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
        'terrain_validity_mode': terrain_validity_mode,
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
                 '--required-radius', str(radius), '--lidar-mount', 'inverted_520', '--duration', '8']
    if mode == 'navigation':
        readiness.append('--startup-held')
    if terrain_validity_mode == 'strict':
        readiness += ['--terrain-validity-mode', 'strict']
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


def ros_guard_and_release(release=False):
    """启动前拒绝重复链；解除保持只更新指定节点的参数，并检查服务确认。"""
    import rclpy
    from rclpy.parameter import Parameter
    from rclpy.signals import SignalHandlerOptions
    from rcl_interfaces.srv import SetParametersAtomically
    from ament_index_python.packages import get_package_prefix

    for package in ('sentry_bringup', 'sentry_localization'):
        prefix = Path(get_package_prefix(package)).absolute()
        if prefix != REPO/'install'/package:
            raise RuntimeError(package+' 的 ROS overlay 不是本仓安装前缀，请先按指南重新 source')
    rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node('new_sentry_trial_guard')
    try:
        if not release:
            deadline = time.monotonic()+1.5
            while time.monotonic() < deadline:
                rclpy.spin_once(node, timeout_sec=.05)
            occupied = [name for name in ('/livox/lidar', '/livox/imu', '/odom', '/cmd_vel')
                        if node.count_publishers(name) > 0]
            if occupied:
                raise RuntimeError('已有运行链发布 '+', '.join(occupied)+'；请先正常停止旧链，不能重复启动')
            return
        client = node.create_client(SetParametersAtomically, '/safety_gate/set_parameters_atomically')
        if not client.wait_for_service(timeout_sec=3):
            raise RuntimeError('安全门参数服务不可达，保持零速')
        request = SetParametersAtomically.Request(parameters=[
            Parameter('startup_inhibit', value=False).to_parameter_msg()])
        future = client.call_async(request)
        rclpy.spin_until_future_complete(node, future, timeout_sec=3)
        if not future.done() or future.exception() is not None or not future.result().result.successful:
            raise RuntimeError('安全门未确认解除启动保持，本次启动失败')
    finally:
        node.destroy_node()
        rclpy.shutdown()


def stop(process):
    if process is None:
        return
    if process.poll() is None:
        try:
            os.killpg(process.pid, signal.SIGINT)
        except ProcessLookupError:
            pass
    try:
        process.wait(timeout=15)
    except subprocess.TimeoutExpired:
        os.killpg(process.pid, signal.SIGKILL)
        process.wait()


def run_plan(plan, mode, directory, timeout):
    stopped = [False]
    handlers = {sig: signal.signal(sig, lambda *_: stopped.__setitem__(0, True))
                for sig in (signal.SIGINT, signal.SIGTERM)}
    child = checker = None
    result = {'配置': plan['配置'], '预检通过': False, '启动保持已解除': False}
    previous_summary = None
    if '地图' in plan:
        result['地图'] = plan['地图']
    try:
        ros_guard_and_release()
        verify_planned_map(plan)
        with (directory/'stack.log').open('w') as log:
            child = subprocess.Popen(plan['启动'], stdin=subprocess.DEVNULL,
                                     stdout=log, stderr=log, start_new_session=True)
        deadline = time.monotonic()+timeout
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
            query_deadline = min(deadline, time.monotonic()+20)
            while checker.poll() is None and time.monotonic() < query_deadline and not stopped[0]:
                if child.poll() is not None:
                    raise RuntimeError('预检期间业务入口已退出')
                time.sleep(.1)
            if checker.poll() is None:
                stop(checker)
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
            if stopped[0] or child.poll() is not None:
                raise RuntimeError('解除保持前启动已中断')
            verify_planned_map(plan)
            ros_guard_and_release(release=True)
            result['启动保持已解除'] = True
        print('预检通过。'+('安全门已解除启动保持，可按现场顺序操作。' if mode == 'navigation'
                          else '建图链持续更新，可按现场诊断顺序采集。'), flush=True)
        print('lio_only 仍要求复现建图起点、车体朝向与云台零位。', flush=True)
        (directory/'trial.json').write_text(json.dumps(result, ensure_ascii=False, indent=2)+'\n')
        while child.poll() is None and not stopped[0]:
            time.sleep(.1)
        return 0 if stopped[0] else (child.returncode or 1)
    except (OSError, ValueError, RuntimeError) as error:
        result['错误'] = str(error)
        print('新车启动失败：'+str(error), flush=True)
        return 1
    finally:
        stop(checker)
        stop(child)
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
    parser.add_argument('--world', required=True, help='本轮新地图 stem，必须以 trial_ 开头')
    parser.add_argument('--robot-radius', required=True, type=float, help='导航圆形轮廓半径，米；必须显式提供有限正数')
    parser.add_argument('--device', default='/dev/gimbal', help='导航串口设备')
    parser.add_argument('--mid360-tag-filter', choices=MID360_TAG_FILTERS, default='strict',
                        help='MID360 质量规则；默认 strict，legacy 恢复旧规则；切换须重启本次栈')
    parser.add_argument('--mid360-self-filter', choices=MID360_SELF_FILTERS, default='chassis_520',
                        help='自车过滤；默认 chassis_520（底盘高21cm、半径0.361m），off 关闭；切换须重启')
    parser.add_argument('--startup-timeout', type=float, default=60, help='启动预检超时秒数')
    parser.add_argument('--terrain-validity-mode', choices=('legacy', 'strict'), default='legacy',
                        help='strict 启用完整地面与消费有效期契约；本机验收配置，尚未实车验收')
    parser.add_argument('--dry-run', action='store_true', help='只校验和显示配置，不连接设备')
    args = parser.parse_args()
    try:
        if not math.isfinite(args.startup_timeout) or args.startup_timeout < 12:
            raise ValueError('启动预检时间必须是至少 12 秒的有限数')
        plan = make_plan(args.mode, args.world, args.robot_radius, args.device,
                         mid360_tag_filter=args.mid360_tag_filter,
                         mid360_self_filter=args.mid360_self_filter,
                         terrain_validity_mode=args.terrain_validity_mode)
    except (ValueError, OSError) as error:
        parser.error(str(error))
    if args.dry_run:
        print(json.dumps(plan, ensure_ascii=False, indent=2))
        return 0
    directory = REPO/'outputs/first_trials'/(datetime.now().strftime('%Y%m%d_%H%M%S_%f')+'_'+args.world)
    directory.mkdir(parents=True)
    settings = plan['配置']
    print(f'模式：{args.mode}；安装：{settings["lidar_mount"]}；地图：{args.world}；半径：{args.robot_radius} m', flush=True)
    print('MID360 质量规则：'+settings['mid360_tag_filter']+'（抽样前筛选）', flush=True)
    print('MID360 自车过滤：'+settings['mid360_self_filter']+'（体素前几何过滤）', flush=True)
    print(f'串口：{args.device}（mock={settings["mock_serial"]}）；时钟：实机；启动保持：{settings["startup_inhibit"]}', flush=True)
    print('本次启动记录：'+str(directory), flush=True)
    return run_plan(plan, args.mode, directory, args.startup_timeout)


if __name__ == '__main__':
    raise SystemExit(main())
