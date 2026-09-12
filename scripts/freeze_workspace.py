#!/usr/bin/env python3
"""冻结实际源码、配置、地图和解引用依赖，并核验重建目录的逐文件内容。"""

import argparse
from datetime import datetime
import hashlib
import json
import os
from pathlib import Path
import stat
import subprocess
import tarfile

from check_source_lock import verify
from source_file_modes import MODE_POLICY, canonical_mode

REPO = Path(__file__).resolve().parents[1]
SKIP = {'.git', 'build', 'install', 'log', '__pycache__', '.pytest_cache', 'Log', 'PCD',
        'node_modules', '.vscode', '.idea'}
ROOT_FILES = ('nav.sh', 'README.md', 'MANIFEST.md', 'SOURCE_LOCK.json', '.gitignore',
              'LICENSE', 'LICENSE.md', 'LICENSE.txt', '.gitmodules', 'dependencies.repos')


def inventory(root):
    files = {}
    candidates = [root/name for name in ROOT_FILES if (root/name).is_file()]
    for name in ('src', 'scripts', 'config', 'tools', 'assets'):
        base = root/name
        if not base.is_dir():
            continue
        visited = set()
        for directory, directories, names in os.walk(base, followlinks=True):
            resolved = Path(directory).resolve()
            if resolved in visited:
                raise ValueError('源码存在循环或重复目录链接：'+str(directory))
            visited.add(resolved)
            directories[:] = sorted(value for value in directories if value not in SKIP)
            for value in names:
                path = Path(directory)/value
                if value not in SKIP and path.is_file():
                    candidates.append(path)
    for path in sorted(candidates):
        files[path.relative_to(root).as_posix()] = {
            'sha256': hashlib.sha256(path.read_bytes()).hexdigest(),
            'size_bytes': path.stat().st_size,
            'executable_bits': canonical_mode(path) & 0o111,
        }
    if not files or not any(name.startswith('src/') for name in files):
        raise ValueError('没有可冻结的源码')
    return files


def freeze(workspace, output):
    lock = json.loads((workspace/'SOURCE_LOCK.json').read_text())
    checked = verify(workspace, lock)
    if not checked['通过']:
        raise ValueError('外部来源核验失败：'+'；'.join(checked['错误']))
    files = inventory(workspace)
    output.mkdir(parents=True, exist_ok=False)
    archive = output/'source.tar.gz'
    def normalized_member(member):
        if not member.isfile():
            raise ValueError('冻结归档只允许实体化普通文件：'+member.name)
        member.mode = 0o644 | files[member.name]['executable_bits']
        member.uid = member.gid = 0
        member.uname = member.gname = ''
        return member
    with tarfile.open(archive, 'w:gz', compresslevel=2, dereference=True) as target:
        for name in files:
            target.add(workspace/name, arcname=name, recursive=False, filter=normalized_member)
    digest = hashlib.sha256(archive.read_bytes()).hexdigest()
    try:
        head = subprocess.check_output(['git', '-C', str(workspace), 'rev-parse', 'HEAD'],
                                       stderr=subprocess.DEVNULL, text=True).strip()
        status = subprocess.check_output(['git', '-C', str(workspace), 'status', '--porcelain=v1', '-uall'],
                                         stderr=subprocess.DEVNULL, text=True)
    except subprocess.CalledProcessError:
        head, status = None, None
    manifest = {'schema_version': 2, 'file_mode_policy': MODE_POLICY,
                'recorded_at': datetime.now().astimezone().isoformat(),
                'git_head': head, 'git_status': status, 'archive_sha256': digest, 'files': files,
                'external_sources': checked,
                '边界': 'Git HEAD 为上下文；交付对象以逐文件内容为准。需另行安装 Humble 与系统依赖。'}
    (output/'source_snapshot.json').write_text(json.dumps(manifest, ensure_ascii=False, indent=2)+'\n')
    (output/'source.tar.gz.sha256').write_text(digest+'  source.tar.gz\n')
    return manifest


def verify_directory(workspace, manifest, check_file_modes=True):
    actual = inventory(workspace)
    expected = manifest.get('files')
    if (manifest.get('schema_version') != 2 or manifest.get('file_mode_policy') != MODE_POLICY or
            not isinstance(expected, dict) or not expected):
        raise ValueError('快照版本、文件模式规则或文件清单非法')
    differences = sorted(name for name in set(actual) | set(expected) if actual.get(name) != expected.get(name))
    mode_differences = []
    if check_file_modes:
        mode_differences = sorted(name for name in set(actual) & set(expected)
            if stat.S_IMODE((workspace/name).stat().st_mode) & 0o111 != expected[name]['executable_bits'])
    return {'通过': not differences and not mode_differences, '文件数': len(actual), '差异': differences,
            '权限已核验': check_file_modes, '执行位差异': mode_differences}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--workspace', type=Path, default=REPO)
    action = parser.add_mutually_exclusive_group(required=True)
    action.add_argument('--output', type=Path, help='创建新的冻结目录，拒绝覆盖')
    action.add_argument('--verify-snapshot', type=Path, help='只读核验此快照与当前目录内容一致')
    parser.add_argument('--ignore-filesystem-modes', action='store_true',
                        help='仅供不支持 POSIX 权限的源码挂载盘核对内容；不能用于交付权限验收')
    args = parser.parse_args()
    try:
        workspace = args.workspace.resolve()
        if args.output:
            manifest = freeze(workspace, args.output.resolve())
            print(f'已冻结 {len(manifest["files"])} 个文件：{args.output}')
            print('SHA256：'+manifest['archive_sha256'])
            return 0
        result = verify_directory(workspace, json.loads(args.verify_snapshot.read_text()),
                                  check_file_modes=not args.ignore_filesystem_modes)
        print(json.dumps(result, ensure_ascii=False, indent=2))
        return 0 if result['通过'] else 1
    except (OSError, ValueError, tarfile.TarError) as error:
        print('冻结或核验失败：'+str(error))
        return 1


if __name__ == '__main__':
    raise SystemExit(main())
