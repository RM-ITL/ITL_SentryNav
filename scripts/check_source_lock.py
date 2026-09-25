#!/usr/bin/env python3
"""核验五项外部源码内容；可访问的链接来源另核对 HEAD/dirty，实体化来源仅为声明。

terrain_analysis 已于 2026-09-14 登记为本仓 fork：基线见
src/terrain_analysis/UPSTREAM_BASELINE.json，本地内容由本仓 Git/交付归档校验。"""

import argparse
from datetime import datetime
import hashlib
import json
import os
from pathlib import Path
import re
import subprocess

from source_file_modes import MODE_POLICY, canonical_mode

REPO = Path(__file__).resolve().parents[1]
EXPECTED_SOURCES = {
    'src/Messages': ('ITL_AutoAim', 'src/Messages'),
    'src/livox_ros_driver2': ('ITL_SentryUpstream', 'src/pb2025_sentry_nav/livox_ros_driver2'),
    'src/pb2025_robot_description': ('ITL_SentryUpstream', 'src/pb2025_robot_description'),
    'src/pointcloud_to_laserscan': ('ITL_SentryUpstream', 'src/pb2025_sentry_nav/pointcloud_to_laserscan'),
    'src/sentry_decision': ('ITL_SentryUpstream', 'src/pb2025_sentry_nav/sentry_decision'),
}
# 已实体化为本仓 fork 的来源：目录存在时必须携带登记基线，且不再按上游内容校验。
FORK_BASELINES = {'src/terrain_analysis': 'UPSTREAM_BASELINE.json'}
SKIP = {'.git', 'build', 'install', 'log', '__pycache__', '.pytest_cache'}


def content_snapshot(root):
    root = Path(root)
    if not root.is_dir():
        raise ValueError('源码目录不存在：'+str(root))
    files = {}
    visited = set()
    for directory, directories, names in os.walk(root, followlinks=True):
        resolved = Path(directory).resolve()
        if resolved in visited:
            raise ValueError('源码含目录循环或重复链接：'+str(directory))
        visited.add(resolved)
        directories[:] = sorted(name for name in directories if name not in SKIP)
        for name in sorted(names):
            if name in SKIP:
                continue
            path = Path(directory)/name
            if not path.is_file():
                raise ValueError('源码含不可读取的条目：'+str(path))
            files[path.relative_to(root).as_posix()] = {
                'sha256': hashlib.sha256(path.read_bytes()).hexdigest(),
                'executable_bits': canonical_mode(path) & 0o111,
            }
    if not files:
        raise ValueError('源码目录为空：'+str(root))
    digest = hashlib.sha256(json.dumps(files, sort_keys=True, separators=(',', ':')).encode()).hexdigest()
    return {'file_count': len(files), 'content_sha256': digest, 'files': files}


def git(repository, *arguments):
    return subprocess.check_output(['git', '-C', str(repository), *arguments],
                                   stderr=subprocess.PIPE, timeout=10, text=True).strip()


def generate(workspace):
    entries = []
    for target, (repository_name, subdirectory) in sorted(EXPECTED_SOURCES.items()):
        repository = workspace.parent/repository_name
        source = workspace/target
        if source.resolve() != (repository/subdirectory).resolve():
            raise ValueError('生成来源锁要求原始依赖路径可辨识：'+target)
        entries.append({
            'path': target, 'source_repository': '../'+repository_name,
            'source_subdirectory': subdirectory, 'repository_head': git(repository, 'rev-parse', 'HEAD'),
            'repository_dirty': bool(git(repository, 'status', '--porcelain')),
            'source_dirty': bool(git(repository, 'status', '--porcelain', '--', subdirectory)),
            **content_snapshot(source),
        })
    return {'schema_version': 2, 'file_mode_policy': MODE_POLICY,
            'recorded_at': datetime.now().astimezone().isoformat(),
            'sources': entries}


def verify(workspace, lock):
    errors, observations = [], []
    entries = lock.get('sources') if isinstance(lock, dict) else None
    if (not isinstance(entries, list) or not entries or
            lock.get('schema_version') != 2 or lock.get('file_mode_policy') != MODE_POLICY):
        return {'通过': False, '错误': ['来源锁版本非法或预期条目为零'], '条目': []}
    paths = [entry.get('path') for entry in entries
             if isinstance(entry, dict) and isinstance(entry.get('path'), str)]
    if len(paths) != len(entries) or len(paths) != len(set(paths)) or set(paths) != set(EXPECTED_SOURCES):
        errors.append('来源锁必须恰好覆盖全部五项外部依赖，不能为空、缺项或重复')
    for entry in entries:
        if (not isinstance(entry, dict) or not isinstance(entry.get('path'), str) or
                entry['path'] not in EXPECTED_SOURCES):
            errors.append('来源锁含未登记的依赖条目')
            continue
        path = entry['path']
        row = {'路径': path, '来源HEAD': entry.get('repository_head'),
               '来源仓库dirty': entry.get('repository_dirty'),
               '来源子目录dirty': entry.get('source_dirty'),
               '内容已核验': False, '来源HEAD已核验': False, 'dirty已核验': False}
        observations.append(row)
        try:
            if (not isinstance(entry.get('repository_head'), str) or
                    not re.fullmatch(r'[0-9a-f]{40}|[0-9a-f]{64}', entry['repository_head']) or
                    any(type(entry.get(key)) is not bool for key in ('repository_dirty', 'source_dirty'))):
                raise ValueError('来源 HEAD/dirty 声明缺失或格式非法')
            actual = content_snapshot(workspace/path)
            row['实际内容SHA256'] = actual['content_sha256']
            row['实际文件数'] = actual['file_count']
            if any(actual[key] != entry.get(key) for key in ('content_sha256', 'file_count', 'files')):
                errors.append(path+' 实际内容与来源锁不一致')
            else:
                row['内容已核验'] = True
            repository_name, subdirectory = EXPECTED_SOURCES[path]
            if entry.get('source_repository') != '../'+repository_name or entry.get('source_subdirectory') != subdirectory:
                errors.append(path+' 来源标识不一致')
            if (workspace/path).is_symlink():
                row['来源形式'] = '上游符号链接；内容及当前来源 Git 状态均核验'
                repository = workspace.parent/repository_name
                if (workspace/path).resolve() != (repository/subdirectory).resolve():
                    errors.append(path+' 链接不再指向登记的来源')
                head = git(repository, 'rev-parse', 'HEAD')
                row['当前仓库HEAD'] = head
                row['当前仓库dirty'] = bool(git(repository, 'status', '--porcelain'))
                row['当前子目录dirty'] = bool(git(repository, 'status', '--porcelain', '--', subdirectory))
                if head != entry.get('repository_head'):
                    errors.append(path+' 来源仓库 HEAD 已变化，请重新审查后更新来源锁')
                else:
                    row['来源HEAD已核验'] = True
                if (row['当前仓库dirty'] != entry['repository_dirty'] or
                        row['当前子目录dirty'] != entry['source_dirty']):
                    errors.append(path+' 来源仓库或子目录 dirty 状态已变化，请审查后更新来源锁')
                else:
                    row['dirty已核验'] = True
            else:
                row['来源形式'] = '已实体化；只核验完整内容，HEAD/dirty 为未独立核验的来源声明'
        except (ValueError, OSError, subprocess.SubprocessError) as error:
            errors.append(path+' 核验失败：'+str(error))
    for package, baseline_name in sorted(FORK_BASELINES.items()):
        folder = workspace/package
        if not folder.exists():
            continue
        baseline = folder/baseline_name
        try:
            data = json.loads(baseline.read_text())
            upstream = data.get('upstream') if isinstance(data, dict) else None
            assert isinstance(upstream, dict), 'upstream 声明缺失'
            if (data.get('package_path') != package or
                    upstream.get('source_subdirectory') != 'src/pb2025_sentry_nav/terrain_analysis' or
                    not re.fullmatch(r'[0-9a-f]{40}', upstream.get('repository_head', '')) or
                    not isinstance(upstream.get('head_files_sha256'), dict)):
                raise ValueError('fork 基线字段缺失或格式非法')
        except (OSError, ValueError, TypeError, AssertionError, json.JSONDecodeError) as error:
            errors.append(package+' fork 基线核验失败：'+str(error))
    return {'通过': not errors, '错误': errors, '条目': observations,
            '来源声明全部核验': bool(observations) and all(
                row['来源HEAD已核验'] and row['dirty已核验'] for row in observations),
            '边界': '实体化副本的 HEAD/dirty 不能由内容推出；声明随 SOURCE_LOCK.json 纳入交付 Git 和归档哈希。'}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--workspace', type=Path, default=REPO)
    parser.add_argument('--lock', type=Path, help='默认工作区根目录 SOURCE_LOCK.json')
    parser.add_argument('--write', action='store_true', help='审查后显式登记当前外部源码状态')
    args = parser.parse_args()
    workspace = args.workspace.resolve()
    path = args.lock or workspace/'SOURCE_LOCK.json'
    try:
        if args.write:
            data = generate(workspace)
            path.write_text(json.dumps(data, ensure_ascii=False, indent=2)+'\n')
            print(f'已记录 {len(data["sources"])} 项来源：{path}')
            return 0
        result = verify(workspace, json.loads(path.read_text()))
        print(json.dumps(result, ensure_ascii=False, indent=2))
        return 0 if result['通过'] else 1
    except (ValueError, OSError, subprocess.SubprocessError) as error:
        print('来源核验失败：'+str(error))
        return 1


if __name__ == '__main__':
    raise SystemExit(main())
