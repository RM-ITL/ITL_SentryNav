#!/usr/bin/env python3
"""只读核验最终化 SQLite bag 的分片清单、数据库和必要话题实际消息。"""

import argparse
from contextlib import closing
import json
from pathlib import Path
import sqlite3

import yaml

from map_validation import load_yaml_document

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
TOPIC_TYPES = {
    **RAW_TYPES,
    **dict.fromkeys(('/aft_mapped_to_init', '/odom'), 'nav_msgs/msg/Odometry'),
    **dict.fromkeys(('/terrain_map', '/terrain_map_ext'), 'sensor_msgs/msg/PointCloud2'),
    '/map': 'nav_msgs/msg/OccupancyGrid',
    **dict.fromkeys(('/tf', '/tf_static'), 'tf2_msgs/msg/TFMessage'),
    **dict.fromkeys(('/sensor/mid360/health', '/localization/status', '/safety_gate/status'),
                   'sentry_interfaces/msg/SensorHealth'),
    **dict.fromkeys(('/cmd_vel_nav2_result', '/cmd_vel_gated', '/cmd_vel', '/chassis/state'),
                   'geometry_msgs/msg/Twist'),
    '/sentry_bridge/status': 'sentry_interfaces/msg/BridgeStatus',
    '/serial/gimbal_joint_state': 'sensor_msgs/msg/JointState',
    **dict.fromkeys(('/local_costmap/costmap_raw', '/global_costmap/costmap_raw'), 'nav2_msgs/msg/Costmap'),
    '/navigate_to_pose/_action/status': 'action_msgs/msg/GoalStatusArray',
    '/mapping/scan': 'sensor_msgs/msg/LaserScan',
}


def nonnegative_int(value, name):
    if type(value) is not int or value < 0:
        raise ValueError(name+' 必须是非负整数')


def read_metadata(directory):
    """验证最终化清单；统计值仅用于和数据库交叉核对，不能代替实际消息。"""
    metadata = directory/'metadata.yaml'
    if metadata.is_symlink() or not metadata.is_file():
        raise ValueError('最终化 bag 必须有普通文件 metadata.yaml')
    data = load_yaml_document(metadata.read_text())
    if not isinstance(data, dict) or not isinstance(data.get('rosbag2_bagfile_information'), dict):
        raise ValueError('缺少 rosbag2_bagfile_information 字段映射')
    info = data['rosbag2_bagfile_information']
    if info.get('storage_identifier') != 'sqlite3':
        raise ValueError('仅支持 sqlite3 证据包')
    if type(info.get('version')) is not int or info['version'] < 1:
        raise ValueError('metadata version 必须是正整数')
    declared = info.get('relative_file_paths')
    if not isinstance(declared, list) or not declared:
        raise ValueError('分片清单为空或不是列表')
    for name in declared:
        if (not isinstance(name, str) or not name or Path(name).name != name or
                Path(name).suffix != '.db3' or '\\' in name):
            raise ValueError('分片路径必须是当前目录内的 db3 文件名')
    if len(set(declared)) != len(declared):
        raise ValueError('分片清单重复')
    for field, key in (('duration', 'nanoseconds'), ('starting_time', 'nanoseconds_since_epoch')):
        if not isinstance(info.get(field), dict):
            raise ValueError(field+' 必须是字段映射')
        nonnegative_int(info[field].get(key), field+'.'+key)
    nonnegative_int(info.get('message_count'), 'message_count')
    topics = info.get('topics_with_message_count')
    if not isinstance(topics, list):
        raise ValueError('topics_with_message_count 必须是列表')
    names = set()
    for topic in topics:
        if not isinstance(topic, dict) or not isinstance(topic.get('topic_metadata'), dict):
            raise ValueError('话题元数据必须是字段映射')
        entry = topic['topic_metadata']
        for field in ('name', 'type', 'serialization_format'):
            if not isinstance(entry.get(field), str) or not entry[field]:
                raise ValueError('话题元数据缺少非空 '+field)
        if entry['name'] in names:
            raise ValueError('元数据话题名称重复')
        names.add(entry['name'])
        nonnegative_int(topic.get('message_count'), '话题 message_count')
    if 'files' in info or info['version'] >= 5:
        files = info.get('files')
        if not isinstance(files, list):
            raise ValueError('files 必须是列表')
        paths = []
        for entry in files:
            if not isinstance(entry, dict) or not isinstance(entry.get('path'), str):
                raise ValueError('files 含非法条目')
            paths.append(entry['path'])
            nonnegative_int(entry.get('message_count'), '分片 message_count')
        if len(paths) != len(set(paths)) or set(paths) != set(declared):
            raise ValueError('files 与 relative_file_paths 分片清单不一致')
    return info


def inspect(directory, mode='raw'):
    """只计声明的分片；实际集合有多项或缺项都失败，不混入残留数据。"""
    directory = Path(directory)
    errors, counts, types, rows = [], {}, {}, []
    regular_directory = directory.is_dir() and not directory.is_symlink()
    actual = {path.name for path in directory.glob('*.db3')} if regular_directory else set()
    info, declared = None, set()
    try:
        if not regular_directory:
            raise ValueError('bag 必须是普通目录，不能是符号链接')
        if any(directory.glob('*.db3-*')):
            errors.append('存在 SQLite 日志/共享内存文件，不能视为最终化分片')
        info = read_metadata(directory)
        declared = set(info['relative_file_paths'])
    except (OSError, ValueError, TypeError, yaml.YAMLError) as error:
        errors.append('元数据非法：'+str(error))
    extra, missing = sorted(actual-declared), sorted(declared-actual)
    if extra:
        errors.append('存在未声明分片，不计入消息：'+'、'.join(extra))
    if missing:
        errors.append('缺少声明分片：'+'、'.join(missing))
    for name in sorted(declared):
        path = directory/name
        row = {'name': path.name, 'size_bytes': 0, 'quick_check': None,
               'message_counts': {}, 'types': {}}
        rows.append(row)
        try:
            if path.is_symlink() or not path.is_file():
                raise ValueError('分片必须是当前目录内的普通文件，不能是符号链接')
            row['size_bytes'] = path.stat().st_size
            with closing(sqlite3.connect(path.resolve().as_uri() + '?mode=ro&immutable=1', uri=True)) as connection:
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
        except (OSError, ValueError, sqlite3.Error) as error:
            row['error'] = str(error)
            errors.append(path.name + ' 无法读取：' + str(error))
    if info is not None:
        if sum(counts.values()) != info['message_count']:
            errors.append('metadata 总消息数与声明分片的实际消息数不一致')
        metadata_topics = {entry['topic_metadata']['name']: entry
                           for entry in info['topics_with_message_count']}
        for name in set(metadata_topics) | set(counts):
            entry = metadata_topics.get(name)
            if entry is None or entry['message_count'] != counts.get(name, 0):
                errors.append('metadata 话题计数与数据库不一致：'+name)
            elif name in types and types[name] != {entry['topic_metadata']['type']}:
                errors.append('metadata 话题类型与数据库不一致：'+name)
        file_counts = {entry['path']: entry['message_count'] for entry in info.get('files', [])}
        for row in rows:
            if row['name'] in file_counts and sum(row['message_counts'].values()) != file_counts[row['name']]:
                errors.append('metadata 分片消息数与数据库不一致：'+row['name'])
    for name, values in types.items():
        if len(values) != 1:
            errors.append('同一话题跨分片类型不一致：' + name)
    structure_errors = list(errors)
    topic_errors = check_topics(counts, types, mode)
    errors.extend(topic_errors)
    return {'通过': not errors, '模式': mode, '分片数': len(rows), '分片': rows,
            '实际分片': sorted(actual), '声明分片': sorted(declared),
            '未声明分片': extra, '缺失分片': missing,
            '消息数': counts, '类型': {name: sorted(value) for name, value in types.items()},
            '结构通过': not structure_errors, '结构错误': structure_errors, '话题错误': topic_errors,
            '错误': errors, '边界': '只证明数据库完整及必要话题有消息；不证明持续采样、数据语义或实车效果。'}


def check_topics(counts, types, mode):
    """Evaluate evidence modes independently using one read of all shards."""
    errors = []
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
    for name in required:
        expected = TOPIC_TYPES[name]
        if set(types.get(name, ())) != {expected}:
            errors.append('必要话题类型错误：' + name)
    return errors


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
