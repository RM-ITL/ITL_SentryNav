#!/usr/bin/env python3
"""实车取证：先启动录制，真实输入就绪后提示，停止后验证每个分片。"""

import argparse
from datetime import datetime
import json
import math
import os
from pathlib import Path
import re
import select
import shutil
import signal
import subprocess
import sys
import time

from check_bag_contents import inspect
from real_evidence_probe import RawInputProbe

REPO = Path(__file__).resolve().parents[1]
COMMON_TOPICS = (
    '/livox/lidar', '/livox/lidar/pointcloud', '/livox/imu', '/sensor/mid360/imu',
    '/sensor/mid360/lidar', '/aft_mapped_to_init', '/odom', '/cloud_registered',
    '/registered_scan', '/terrain_map', '/terrain_map_ext', '/mapping/scan', '/map',
    '/tf', '/tf_static', '/sensor/mid360/health', '/localization/status',
    '/sentry_frame_adapter/status', '/safety_gate/status', '/cmd_vel_nav2_result',
    '/cmd_vel_gated', '/cmd_vel', '/cmd_spin', '/sentry_bridge/status',
    '/serial/gimbal_joint_state', '/chassis/state', '/rosout',
    # A 批（task-2026-09-14-near-cloud-software.md）：地面可用性、有效期、
    # 过期拒绝与同帧配对状态；诊断云留供离线观察暂停时的残差。
    '/terrain_map_status', '/terrain_map_ext_status',
    '/terrain_map_health', '/terrain_map_ext_health',
    '/terrain_map_diag', '/terrain_map_ext_diag',
    '/local_costmap/terrain_consumer_status', '/global_costmap/terrain_consumer_status',
    '/mapping/scan_expiring_raw', '/mapping/scan_expiring',
    '/mapping/projection_status', '/mapping/scan_gate_status', '/mapping/slam_status',
)
NAV_ONLY_TOPICS = ('/local_costmap/costmap_raw', '/global_costmap/costmap_raw',
                   '/plan', '/navigate_to_pose/_action/status')


def positive_int(value):
    if not re.fullmatch('[1-9][0-9]*', value):
        raise argparse.ArgumentTypeError('必须是正整数')
    return int(value)


def positive_float(value):
    number = float(value)
    if not math.isfinite(number) or number <= 0:
        raise argparse.ArgumentTypeError('必须是有限正数')
    return number


def parser():
    result = argparse.ArgumentParser(description=__doc__)
    result.add_argument('--label', required=True, help='本次取证名称，字母/数字/下划线/连字符')
    result.add_argument('--mode', required=True, choices=('mapping', 'navigation'))
    result.add_argument('--root', type=Path, default=REPO/'outputs/real_runs')
    result.add_argument('--min-free-mib', type=positive_int, default=10240,
                        help='启动和运行中的最小剩余空间，MiB')
    result.add_argument('--max-shard-gib', '--max-bag-gib', type=positive_int, default=2,
                        help='单个 SQLite 分片上限，GiB；不是录包总量限制')
    result.add_argument('--duration', type=positive_float, help='可选自动停止秒数；默认 Ctrl-C 停止')
    result.add_argument('--param-timeout', type=positive_float, default=5.0, help='每项参数快照超时秒数')
    result.add_argument('--stop-timeout', type=positive_float, default=30.0, help='录制器刷盘超时秒数')
    result.add_argument('--command-timeout', type=positive_float, default=30.0, help='bag info/reindex 超时秒数')
    result.add_argument('--dry-run', action='store_true', help='显示清单，不开始录制')
    result.add_argument('--use-sim-time', action='store_true',
                        help='仅用于已有 bag 的 /clock 回放验证；实车采集保持默认系统时间')
    result.add_argument('--force', action='store_true', help='旧选项兼容；不会绕过就绪和完整性检查')
    return result


def write_json(path, data):
    temporary = path.with_suffix(path.suffix+'.tmp')
    temporary.write_text(json.dumps(data, ensure_ascii=False, indent=2, allow_nan=False)+'\n')
    temporary.replace(path)


def free_mib(root):
    result = subprocess.run(['df', '--output=avail', '-m', '--', str(root)],
                            capture_output=True, text=True, timeout=3, check=True)
    return int(result.stdout.strip().splitlines()[-1])


def signal_group(process, sig):
    if process.poll() is None:
        try:
            os.killpg(process.pid, sig)
        except ProcessLookupError:
            pass


def command_to_file(command, path, timeout):
    """超时回收整组子进程，不留下 CLI 或参数服务查询进程。"""
    with path.open('w') as output:
        process = subprocess.Popen(command, stdout=output, stderr=subprocess.STDOUT,
                                   start_new_session=True)
        try:
            return process.wait(timeout=timeout)
        except subprocess.TimeoutExpired:
            signal_group(process, signal.SIGKILL)
            process.wait()
            return 124


class SnapshotTasks:
    """录制器启动之后并行取快照，参数节点缺失不会拖住原始数据采集。"""

    def __init__(self, directory, timeout):
        self.tasks, self.results = [], {}
        commands = {'node_list': ['ros2', 'node', 'list', '--no-daemon']}
        for name in ('point_lio', 'pose_adapter', 'mid360_pipeline_node', 'safety_gate',
                     'cmd_vel_adapter', 'sentry_bridge', 'slam_toolbox'):
            commands['params_'+name] = ['ros2', 'param', 'dump', '/'+name]
        for name, command in commands.items():
            path = directory/(name+('.yaml' if name.startswith('params_') else '.txt'))
            try:
                output = path.open('w')
            except OSError:
                self.poll(close=True)
                raise
            try:
                process = subprocess.Popen(command, stdout=output, stderr=subprocess.STDOUT,
                                           start_new_session=True)
            except OSError:
                output.close()
                self.poll(close=True)
                raise
            self.tasks.append((name, process, output, time.monotonic()+timeout))

    def poll(self, close=False):
        pending = []
        for name, process, output, deadline in self.tasks:
            timed_out = process.poll() is None and (close or time.monotonic() >= deadline)
            if timed_out:
                signal_group(process, signal.SIGKILL)
            if timed_out or process.poll() is not None:
                code = process.wait()
                self.results[name] = {'退出码': code, '超时或录制已结束': timed_out}
                output.close()
            else:
                pending.append((name, process, output, deadline))
        self.tasks = pending


def save_context(directory):
    for args, name in ((['git', '-C', str(REPO), 'rev-parse', 'HEAD'], 'git_head.txt'),
                       (['git', '-C', str(REPO), 'status', '--short'], 'git_status.txt'),
                       (['git', '-C', str(REPO), 'diff', '--stat'], 'git_diff_stat.txt')):
        command_to_file(args, directory/name, 3)
    environment = {key: value for key, value in os.environ.items()
                   if key.startswith(('ROS_', 'RMW_', 'FASTRTPS_', 'FASTDDS_', 'CYCLONEDDS_'))}
    write_json(directory/'ros_env.json', environment)


def run(args, probe_factory=None):
    """只在正常停止、真实输入已就绪、数据库及 bag info 均成功时返回零。"""
    topics = COMMON_TOPICS + (NAV_ONLY_TOPICS if args.mode == 'navigation' else ())
    qos = REPO/'src/sentry_sensor_pipeline/config/real_navigation_bag_qos.yaml'
    if not qos.is_file():
        raise RuntimeError('找不到 real_navigation_bag_qos.yaml，请检查仓库完整性')
    args.root.mkdir(parents=True, exist_ok=True)
    available = free_mib(args.root)
    if available < args.min_free_mib:
        raise RuntimeError(f'剩余空间不足：{available} MiB < {args.min_free_mib} MiB')
    directory = args.root/(datetime.now().strftime('%Y%m%d_%H%M%S_%f')+'_'+args.label)
    if args.dry_run:
        print(f'mode: {args.mode}\nrun_dir: {directory}\nqos_file: {qos}')
        print(f'min_free_mib: {args.min_free_mib}\nmax_shard_gib: {args.max_shard_gib}（单分片）')
        print('topics:\n'+'\n'.join('  '+topic for topic in topics))
        return 0
    if not shutil.which('ros2'):
        raise RuntimeError('未找到 ros2：先 source Humble 和本工作区 install')

    directory.mkdir()
    (directory/'topics.txt').write_text('\n'.join(topics)+'\n')
    report = {'label': args.label, 'mode': args.mode, 'state': 'STARTING',
              'use_sim_time': args.use_sim_time,
              'start_iso': datetime.now().astimezone().isoformat(), 'topics_requested': topics,
              'max_shard_gib': args.max_shard_gib, 'ready_once': False, 'failures': [],
              '边界': 'VERIFIED 仅表示录制闭环和四路原始输入完整性；业务链或实车通过需另行验收。'}
    stopped = {'reason': None}
    previous_handlers = {}
    recorder = probe = snapshots = None
    log = (directory/'bag.log').open('w')
    events = (directory/'events.log').open('a', buffering=1)

    def event(message):
        try:
            events.write(f'[{datetime.now().astimezone().isoformat()}] {message}\n')
        except OSError as error:
            # ENOSPC 等写入失败不能跳过录制器的 SIGINT 与 wait。
            failure = '事件日志写入失败：'+str(error)
            if failure not in report['failures']:
                report['failures'].append(failure)
            stopped['reason'] = stopped['reason'] or '事件日志写入失败'

    def on_signal(sig, _frame):
        stopped['reason'] = stopped['reason'] or '人工停止 '+signal.Signals(sig).name

    for sig in (signal.SIGINT, signal.SIGTERM):
        previous_handlers[sig] = signal.signal(sig, on_signal)
    try:
        command = [
            'ros2', 'bag', 'record', '--storage', 'sqlite3',
            '--qos-profile-overrides-path', str(qos),
            '--max-bag-size', str(args.max_shard_gib*1024**3),
            '-o', str(directory/'bag')]
        if args.use_sim_time:
            command.append('--use-sim-time')
        recorder = subprocess.Popen(command+list(topics), stdin=subprocess.DEVNULL,
            stdout=log, stderr=subprocess.STDOUT,
            start_new_session=True)
        event('STARTING：录制器已启动，等待四路真实输入')
        print(f'录制器运行中，尚未取得必要数据：{directory}', flush=True)
        print('输入一行文本并回车记录事件；Ctrl-C 停止并校验。', flush=True)
        write_json(directory/'manifest.json', report)
        snapshots = SnapshotTasks(directory, args.param_timeout)
        probe = probe_factory() if probe_factory else RawInputProbe(args.use_sim_time)
        save_context(directory)
        start, next_check, next_notice = time.monotonic(), 0.0, 0.0
        stdin_open = True
        pending_event = b''
        while stopped['reason'] is None:
            if recorder.poll() is not None:
                report['failures'].append('录制器自行退出')
                stopped['reason'] = '录制器自行退出'
                break
            if args.duration is not None and time.monotonic()-start >= args.duration:
                stopped['reason'] = '录制时限到达'
                break
            probe.spin_once()
            snapshots.poll()
            now = time.monotonic()
            if now >= next_check:
                next_check = now+0.5
                available = free_mib(args.root)
                report['last_free_mib'] = available
                if available < args.min_free_mib:
                    report['failures'].append(f'运行中剩余空间不足：{available} MiB')
                    stopped['reason'] = '磁盘水位不足'
                    break
                report['inputs'] = probe.snapshot()
                ready = report['inputs']['就绪']
                state = 'READY' if ready else 'STARTING'
                if state != report['state']:
                    report['state'] = state
                    event(state+('：四路原始输入已就绪' if ready else '：必要输入中断或无效'))
                    print('录制就绪：四路原始输入类型正确，实际消息及测量戳持续推进。' if ready else
                          '录制器运行中，尚未取得必要数据：输入中断或无效。', flush=True)
                report['ready_once'] = report['ready_once'] or ready
                if not ready and now >= next_notice:
                    next_notice = now+5
                    missing = [name for name, data in report['inputs']['话题'].items() if not data['就绪']]
                    print('未就绪输入：'+'、'.join(missing), flush=True)
                write_json(directory/'manifest.json', report)
            if stdin_open:
                try:
                    readable, _, _ = select.select([sys.stdin], [], [], 0)
                    if readable:
                        # 管道中可能只有半行；readline 会阻塞磁盘监测和停止请求。
                        chunk = os.read(sys.stdin.fileno(), 4096)
                        stdin_open = bool(chunk)
                        pending_event += chunk
                        if not chunk and pending_event:
                            pending_event += b'\n'
                        while b'\n' in pending_event:
                            line, pending_event = pending_event.split(b'\n', 1)
                            message = line.decode('utf-8', errors='replace').strip()
                            if message:
                                event(message)
                                print('事件已记录：'+message, flush=True)
                        if len(pending_event) > 65536:
                            event('事件文本过长，已截断：'+pending_event[:65536].decode('utf-8', errors='replace'))
                            pending_event = b''
                except (OSError, ValueError):
                    stdin_open = False
    except Exception as error:
        report['failures'].append('录制管理失败：'+str(error))
        stopped['reason'] = stopped['reason'] or '管理异常'
    finally:
        report['state'] = 'STOPPING'
        report['stop_reason'] = stopped['reason']
        event('STOPPING：'+str(stopped['reason']))
        if recorder is not None:
            # 无论已经退出还是仍活着，都保存 Popen 的真实退出状态。
            signal_group(recorder, signal.SIGINT)
            try:
                report['recorder_exit_code'] = recorder.wait(timeout=args.stop_timeout)
            except subprocess.TimeoutExpired:
                report['failures'].append('录制器刷盘超时，已强制终止')
                signal_group(recorder, signal.SIGKILL)
                report['recorder_exit_code'] = recorder.wait()
            if report['recorder_exit_code'] not in (0, 130, -signal.SIGINT):
                report['failures'].append('录制器异常退出：'+str(report['recorder_exit_code']))
        else:
            report['failures'].append('录制器未能启动')
        try:
            if snapshots:
                snapshots.poll(close=True)
                report['snapshots'] = snapshots.results
        except Exception as error:
            report['failures'].append('参数快照收尾失败：'+str(error))
        try:
            if probe:
                probe.close()
        except Exception as error:
            report['failures'].append('输入探针收尾失败：'+str(error))
        log.close()
        if not report['ready_once']:
            report['failures'].append('未曾取得四路就绪原始输入')
        try:
            code = command_to_file(['ros2', 'bag', 'info', str(directory/'bag')],
                                   directory/'bag_info.txt', args.command_timeout)
            report['bag_info_initial_exit_code'] = code
            if code != 0:
                report['reindex_exit_code'] = command_to_file(
                    ['ros2', 'bag', 'reindex', str(directory/'bag')],
                    directory/'bag_reindex.txt', args.command_timeout)
                code = command_to_file(['ros2', 'bag', 'info', str(directory/'bag')],
                                       directory/'bag_info_after_reindex.txt', args.command_timeout)
                if report['reindex_exit_code'] != 0:
                    report['failures'].append('bag reindex 失败')
            report['bag_info_exit_code'] = code
            if code != 0:
                report['failures'].append('最终 ros2 bag info 失败')
            checked = inspect(directory/'bag', 'raw')
            report['bag_check'] = checked
            report['bag_shards'] = checked['分片']
            report['total_bag_bytes'] = sum(row['size_bytes'] for row in checked['分片'])
            report['message_counts'] = checked['消息数']
            report['failures'].extend(checked['错误'])
        except Exception as error:
            report['failures'].append('录包校验失败：'+str(error))
        report['state'] = 'FAILED' if report['failures'] else 'VERIFIED'
        report['end_iso'] = datetime.now().astimezone().isoformat()
        event(report['state'])
        if report['failures']:
            report['state'] = 'FAILED'
        try:
            events.close()
            report['event_count'] = len((directory/'events.log').read_text().splitlines())
            write_json(directory/'manifest.json', report)
        except OSError as error:
            report['failures'].append('最终记录无法写入：'+str(error))
            report['state'] = 'FAILED'
        finally:
            for sig, handler in previous_handlers.items():
                signal.signal(sig, handler)
    print(f"{report['state']}，证据目录：{directory}", flush=True)
    for error in report['failures']:
        print('失败：'+error, file=sys.stderr)
    return 1 if report['failures'] else 0


def main():
    arguments = parser()
    args = arguments.parse_args()
    if not re.fullmatch('[A-Za-z0-9][A-Za-z0-9_-]*', args.label):
        arguments.error('--label 只允许字母、数字、下划线与连字符，并以字母或数字开头')
    if '--max-bag-gib' in sys.argv:
        print('旧参数 --max-bag-gib 仅限制单分片，请改用 --max-shard-gib。', file=sys.stderr)
    if args.force:
        print('--force 已无需使用：允许先启动录制，所有就绪和完整性检查仍生效。', file=sys.stderr)
    try:
        return run(args)
    except (OSError, ValueError, RuntimeError, subprocess.SubprocessError) as error:
        print('取证失败：'+str(error), file=sys.stderr)
        return 1


if __name__ == '__main__':
    raise SystemExit(main())
