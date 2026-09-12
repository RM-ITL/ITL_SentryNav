#!/usr/bin/env python3
"""读取机器配置：命令参数 > 环境变量 > 选定 JSON > 通用默认值。"""

import argparse
import json
import os
from pathlib import Path
import re

REPO = Path(__file__).resolve().parents[1]
FIELDS = {
    'user': ('NUC_USER', 'shaobing'),
    'host': ('NUC_HOST', '192.168.8.117'),
    'workspace': ('NUC_WS', '~/ros_ws/ITL_SentryNav'),
    'ros_setup': ('NUC_ROS_SETUP', '/opt/ros/humble/setup.bash'),
    'small_gicp_dir': ('NUC_SMALL_GICP_DIR', '~/ros_ws/_vendor/ITL_SentryNav/small_gicp_78f2e7a'),
}


def load(machine='nuc', overrides=None, environ=None, root=REPO):
    environ = os.environ if environ is None else environ
    overrides = overrides or {}
    path = Path(machine).expanduser() if '/' in machine or machine.endswith('.json') else (
        Path(root)/'config/machines'/(machine+'.json'))
    profile = json.loads(path.read_text())
    if not isinstance(profile, dict) or set(profile)-set(FIELDS):
        raise ValueError('机器配置只能包含 '+', '.join(FIELDS))
    result = {}
    for key, (environment, fallback) in FIELDS.items():
        value = overrides.get(key)
        if value is None:
            value = environ.get(environment, profile.get(key, fallback))
        if not isinstance(value, str) or not value or any(c in value for c in '\r\n\0'):
            raise ValueError(key+' 必须是非空单行字符串')
        if key == 'user' and not re.fullmatch(r'[a-zA-Z_][a-zA-Z0-9_-]*', value):
            raise ValueError('NUC 用户名非法')
        if key == 'host' and not re.fullmatch(r'[a-zA-Z0-9][a-zA-Z0-9.:-]*', value):
            raise ValueError('NUC 主机名或地址非法')
        if key in ('workspace', 'ros_setup', 'small_gicp_dir') and not value.startswith(('/', '~/')):
            raise ValueError(key+' 必须是绝对路径或 ~/ 路径')
        result[key] = value
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--machine', default=os.environ.get('SENTRY_MACHINE', 'nuc'))
    parser.add_argument('--lines', action='store_true', help='按固定字段顺序输出单行值，供 nav.sh 读取')
    for key in FIELDS:
        parser.add_argument('--'+key.replace('_', '-'))
    args = parser.parse_args()
    try:
        config = load(args.machine, {key: getattr(args, key) for key in FIELDS})
    except (OSError, ValueError) as error:
        parser.error(str(error))
    print('\n'.join(config.values()) if args.lines else json.dumps(config, ensure_ascii=False, indent=2))


if __name__ == '__main__':
    main()
