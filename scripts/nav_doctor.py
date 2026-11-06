#!/usr/bin/env python3
"""只读检查本机环境/安装/来源；--runtime 显式转交现有运行预检。"""

import argparse
import json
import os
from pathlib import Path
import subprocess
import sys

from check_source_lock import verify

REPO = Path(__file__).resolve().parents[1]


def environment_report(root=REPO, environ=None):
    environment = os.environ if environ is None else environ
    checks = []
    def check(name, passed, detail):
        checks.append({'项目': name, '通过': bool(passed), '详情': detail})
    check('ROS Humble 环境', environment.get('ROS_DISTRO') == 'humble',
          {'实际': environment.get('ROS_DISTRO'), '要求': 'humble',
           '操作': '先 source /opt/ros/humble/setup.bash，再 source 本仓 install/local_setup.bash'})
    for package in ('sentry_bringup', 'sentry_localization'):
        expected = root/'install'/package
        try:
            from ament_index_python.packages import get_package_prefix
            actual = Path(get_package_prefix(package)).absolute()
            check(package+' 安装来源', actual == expected and expected.is_dir(),
                  {'实际': str(actual), '要求': str(expected)})
        except (ImportError, LookupError) as error:
            check(package+' 安装来源', False, str(error))
    for variable in ('FASTDDS_DEFAULT_PROFILES_FILE', 'FASTRTPS_DEFAULT_PROFILES_FILE'):
        path = environment.get(variable)
        if path:
            check(variable, Path(path).expanduser().is_file(), {'配置文件': path})
    try:
        result = verify(root, json.loads((root/'SOURCE_LOCK.json').read_text()))
        check('外部源码来源锁', result['通过'], result)
    except (OSError, ValueError, KeyError) as error:
        check('外部源码来源锁', False, str(error))
    return {'检查': checks, '通过': all(item['通过'] for item in checks),
            '范围': '本机环境、安装来源和外部源码；未查询运行话题、连接 NUC 或发布控制命令'}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--runtime', action='store_true', help='执行只读运行预检，其余参数原样传给 check_runtime_readiness')
    parser.add_argument('--json', action='store_true', help='本机检查输出 JSON')
    parser.add_argument('--bundle', type=Path, help='本次冻结计划，--runtime 必需；不重新读取活动配置')
    parser.add_argument('--mode', choices=('mapping', 'navigation'))
    parser.add_argument('--required-radius', type=float)
    parser.add_argument('--lidar-mount', choices=('legacy', 'inverted_520'))
    parser.add_argument('--duration', type=float)
    parser.add_argument('--startup-held', action='store_true')
    parser.add_argument('--simulation', action='store_true')
    parser.add_argument('--output', type=Path, help='运行预检 JSON 证据路径，需 --runtime')
    args = parser.parse_args()
    runtime_options = ('bundle', 'mode', 'required_radius', 'lidar_mount', 'duration', 'startup_held', 'simulation', 'output')
    if not args.runtime and any(getattr(args, key) is not None and getattr(args, key) is not False for key in runtime_options):
        parser.error('运行参数需要显式 --runtime')
    if args.runtime:
        if args.bundle is None:
            parser.error('--runtime requires --bundle from the observed run; no implicit config/budget fallback')
        if args.json:
            parser.error('运行预检使用 --output 保存 JSON')
        command = ['ros2', 'run', 'sentry_bringup', 'check_runtime_readiness']
        for key in runtime_options:
            value = getattr(args, key)
            if value is not None and value is not False:
                command.append('--'+key.replace('_', '-'))
                if value is not True:
                    command.append(str(value))
        try:
            return subprocess.call(command)
        except OSError as error:
            print('无法运行预检：'+str(error), file=sys.stderr)
            return 1
    report = environment_report()
    if args.json:
        print(json.dumps(report, ensure_ascii=False, indent=2))
    else:
        for item in report['检查']:
            print(('通过' if item['通过'] else '失败')+'：'+item['项目'])
            if not item['通过']:
                print('  '+json.dumps(item['详情'], ensure_ascii=False))
        print(report['范围'])
    return 0 if report['通过'] else 1


if __name__ == '__main__':
    raise SystemExit(main())
