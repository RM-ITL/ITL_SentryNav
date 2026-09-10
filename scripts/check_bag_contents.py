#!/usr/bin/env python3
"""只读核验所有 SQLite 分片、必要话题类型与实际消息数。"""

import argparse
import json
from pathlib import Path
import sqlite3

import yaml

RAW_TYPES = {
    '/livox/lidar': 'livox_ros_driver2/msg/CustomMsg',
    '/livox/lidar/pointcloud': 'sensor_msgs/msg/PointCloud2',
    '/livox/imu': 'sensor_msgs/msg/Imu',
    '/sensor/mid360/imu': 'sensor_msgs/msg/Imu',
}
LOCALIZATION = ('/aft_mapped_to_init', '/odom', '/terrain_map', '/terrain_map_ext',
                '/map', '/tf', '/tf_static', '/sensor/mid360/health', '/localization/status')
NAVIGATION = ('/cmd_vel_nav2_result', '/cmd_vel_gated', '/cmd_vel',
              '/sentry_bridge/status', '/safety_gate/status', '/serial/gimbal_joint_state',
              '/chassis/state', '/local_costmap/costmap_raw', '/global_costmap/costmap_raw',
              '/navigate_to_pose/_action/status')


def inspect(directory, mode='raw'):
    """不信任 metadata 的汇总数；检查每个实际及声明的分片。"""
    directory = Path(directory)
    errors, counts, types, rows = [], {}, {}, []
    shards = set(directory.glob('*.db3'))
    metadata = directory / 'metadata.yaml'
    if metadata.exists():
        try:
            info = yaml.safe_load(metadata.read_text())['rosbag2_bagfile_information']
            if info.get('storage_identifier') != 'sqlite3':
                raise ValueError('仅支持 sqlite3 证据包')
            declared = info['relative_file_paths']
            if not isinstance(declared, list) or not declared or len(set(declared)) != len(declared):
                raise ValueError('分片清单为空或重复')
            for name in declared:
                path = Path(name)
                if path.is_absolute() or len(path.parts) != 1 or path.suffix != '.db3':
                    raise ValueError('分片路径必须是当前目录内的 db3 文件')
                shards.add(directory / path)
        except (OSError, ValueError, KeyError, TypeError, yaml.YAMLError) as error:
            errors.append('元数据非法：' + str(error))
    if not shards:
        errors.append('没有找到 SQLite 分片')
    for path in sorted(shards):
        row = {'name': path.name, 'size_bytes': 0, 'quick_check': None,
               'message_counts': {}, 'types': {}}
        rows.append(row)
        try:
            row['size_bytes'] = path.stat().st_size
            with sqlite3.connect(path.resolve().as_uri() + '?mode=ro', uri=True) as connection:
                integrity = connection.execute('PRAGMA quick_check').fetchall()
                row['quick_check'] = [item[0] for item in integrity]
                if integrity != [('ok',)]:
                    errors.append(path.name + ' 数据库检查失败：' + repr(integrity))
                for name, kind, count in connection.execute(
                        'SELECT t.name, t.type, COUNT(m.id) FROM topics t LEFT JOIN messages m '
                        'ON m.topic_id=t.id GROUP BY t.id'):
                    row['message_counts'][name] = row['message_counts'].get(name, 0) + count
                    row['types'].setdefault(name, []).append(kind)
                    counts[name] = counts.get(name, 0) + count
                    types.setdefault(name, set()).add(kind)
                orphaned = connection.execute(
                    'SELECT COUNT(*) FROM messages m LEFT JOIN topics t ON m.topic_id=t.id '
                    'WHERE t.id IS NULL OR length(m.data)=0').fetchone()[0]
                if orphaned:
                    errors.append(path.name + ' 含没有话题定义或负载为空的消息')
        except (OSError, sqlite3.Error) as error:
            row['error'] = str(error)
            errors.append(path.name + ' 无法读取：' + str(error))
    required = tuple(RAW_TYPES)
    if mode in ('mapping', 'navigation'):
        required += LOCALIZATION
    if mode == 'mapping':
        required += ('/mapping/scan',)
    elif mode == 'navigation':
        required += NAVIGATION
    elif mode != 'raw':
        errors.append('未知检查模式：' + str(mode))
    for name in required:
        if counts.get(name, 0) <= 0:
            errors.append('必要话题没有消息：' + name)
    for name, expected in RAW_TYPES.items():
        if types.get(name, set()) != {expected}:
            errors.append('必要话题类型错误：' + name)
    for name, values in types.items():
        if len(values) != 1:
            errors.append('同一话题跨分片类型不一致：' + name)
    return {'通过': not errors, '模式': mode, '分片数': len(rows), '分片': rows,
            '消息数': counts, '类型': {name: sorted(value) for name, value in types.items()},
            '错误': errors, '边界': '只证明数据库完整及必要话题有消息；不证明持续采样、数据语义或实车效果。'}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('bag', type=Path, help='已停止录制的 bag 目录，不自动修改或 reindex')
    parser.add_argument('--mode', choices=('raw', 'mapping', 'navigation'), default='raw',
                        help='raw 检查诊断原始输入，其他模式还要求对应业务链完整')
    parser.add_argument('--output', type=Path, help='另存 JSON 检查结果')
    args = parser.parse_args()
    result = inspect(args.bag, args.mode)
    text = json.dumps(result, ensure_ascii=False, indent=2) + '\n'
    if args.output:
        args.output.write_text(text)
    print(text, end='')
    return 0 if result['通过'] else 1


if __name__ == '__main__':
    raise SystemExit(main())
