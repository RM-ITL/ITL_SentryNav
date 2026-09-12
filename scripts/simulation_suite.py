#!/usr/bin/env python3
"""在独立录包会话中运行完整仿真链的六项判据，保留每项结果并正常收尾。"""

import argparse
from datetime import datetime
import json
import os
from pathlib import Path
import signal
import subprocess

REPO = Path(__file__).resolve().parents[1]
# 静止几何先测；每个运动任务使用新会话，避免起点和 lifecycle 状态互相污染。
GROUPS = (
    ('geometry_and_time', ('verify_height_gate', 'verify_terrain_geometry', 'verify_timestamp_alignment')),
    ('navigation', ('verify_nav_loop',)),
    ('obstacle', ('verify_obstacle_avoidance',)),
    ('safety', ('verify_safety_gate',)),
)


def run_group(name, checks, output, report):
    directory = output/name
    directory.mkdir()
    environment = dict(os.environ, SESSIONS_ROOT=str(directory/'recording_sessions'),
                       STATE_FILE=str(directory/'recording_sessions/current_session.env'),
                       ROS_LOCALHOST_ONLY='1', ROS_DOMAIN_ID=os.environ.get('SENTRY_VERIFY_DOMAIN_ID', '223'))
    manager = ['bash', str(REPO/'scripts/run_with_recording.sh')]
    cleanup = None
    try:
        with (directory/'start.log').open('w') as log:
            subprocess.run(manager+['start', '--full', '--profile', 'force', '--note', name],
                           cwd=REPO, env=environment, stdout=log, stderr=log, check=True, timeout=240)
        for check in checks:
            print('仿真判据：'+check+'；会话：'+name, flush=True)
            command = ['ros2', 'run', 'sentry_simulation', check, '--ros-args', '-p', 'use_sim_time:=true']
            with (directory/(check+'.log')).open('w') as log:
                completed = subprocess.run(command, env=environment, cwd=REPO,
                                           stdout=log, stderr=log, timeout=180)
            report['checks'].append({'name': check, 'session': name, 'command': command,
                                     'returncode': completed.returncode})
            if completed.returncode != 0:
                raise RuntimeError(check+' 失败，停止本轮以保留故障场景')
    finally:
        try:
            with (directory/'stop.log').open('w') as log:
                cleanup = subprocess.run(manager+['stop'], cwd=REPO, env=environment,
                                         stdout=log, stderr=log, timeout=120)
            report['cleanup'].append({'session': name, 'returncode': cleanup.returncode})
        except (OSError, subprocess.SubprocessError) as error:
            report['cleanup'].append({'session': name, 'error': str(error)})
        if cleanup is None or cleanup.returncode != 0:
            raise RuntimeError(name+' 会话未能正常收尾，见 stop.log')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', required=True, type=Path)
    args = parser.parse_args()
    output = args.output.resolve()
    output.mkdir(parents=True, exist_ok=True)
    report = {'scope': '完整 force 仿真链，默认 legacy 几何；六项判据，运动任务使用独立会话；不含长时漂移/IMU/云台专项',
              'started_at': datetime.now().astimezone().isoformat(), 'checks': [], 'cleanup': [], 'passed': False}
    def interrupted(*_):
        raise KeyboardInterrupt
    previous = signal.signal(signal.SIGTERM, interrupted)
    try:
        for name, checks in GROUPS:
            run_group(name, checks, output, report)
        report['passed'] = True
    except (OSError, RuntimeError, subprocess.SubprocessError, KeyboardInterrupt) as error:
        report['error'] = str(error) or '验证被中断'
    finally:
        signal.signal(signal.SIGTERM, previous)
        report['finished_at'] = datetime.now().astimezone().isoformat()
        (output/'simulation_suite.json').write_text(json.dumps(report, ensure_ascii=False, indent=2)+'\n')
    print(json.dumps(report, ensure_ascii=False, indent=2))
    return 0 if report['passed'] else 1


if __name__ == '__main__':
    raise SystemExit(main())
