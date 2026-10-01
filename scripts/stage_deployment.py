#!/usr/bin/env python3
"""Stage tracked working-tree source with content identity and normalized modes.

No SSH or remote writes. Untracked deployable files must be intentionally added
to Git's index before they can become part of a deployment. Modified tracked
files are included verbatim and recorded as dirty, not silently replaced by HEAD.
"""
import argparse
from datetime import datetime
import hashlib
import json
from pathlib import Path, PurePosixPath
import shutil
import subprocess

from source_file_modes import canonical_mode, MODE_POLICY

ROOT_FILES = {'nav.sh', 'README.md', 'MANIFEST.md', 'SOURCE_LOCK.json', '.gitignore'}
TREES = {'src', 'scripts', 'config'}
SKIP = {'.git', '__pycache__', '.pytest_cache', 'build', 'install', 'log'}
PRESERVED = ('src/sentry_localization/maps/reality', 'src/sentry_localization/pcd/reality')


def deployable(name):
    p = PurePosixPath(name)
    if p.is_absolute() or '..' in p.parts or any(part in SKIP for part in p.parts):
        return False
    if any(name == prefix or name.startswith(prefix+'/') for prefix in PRESERVED):
        return False
    return name in ROOT_FILES or bool(p.parts and p.parts[0] in TREES)


def git(root, *args):
    return subprocess.check_output(['git', '-C', str(root), *args])


def stage(root, output):
    root, output = Path(root).resolve(), Path(output).resolve()
    if output.exists():
        raise ValueError('Staging output already exists: '+str(output))
    untracked = [n.decode() for n in git(root, 'ls-files', '--others', '--exclude-standard', '-z').split(b'\0') if n]
    unexpected = sorted(n for n in untracked if deployable(n))
    if unexpected:
        raise ValueError('Untracked deployment files; add intended source to the index first: '+', '.join(unexpected))
    names = sorted({n.decode() for n in git(root, 'ls-files', '-z').split(b'\0') if n})
    selected = []
    for name in names:
        if not deployable(name):
            continue
        path = root/name
        if path.is_symlink():
            raise ValueError('Deployment requires materialized tracked files, not symlinks: '+name)
        if path.is_file():
            selected.append(name)
        elif path.exists():
            raise ValueError('Not a regular source file: '+name)
        # A tracked file intentionally deleted in the working tree is omitted.
    if 'nav.sh' not in selected or not any(n.startswith('src/') for n in selected):
        raise ValueError('Incomplete deployment source')
    manifest = {'schema_version': 1, 'created_at': datetime.now().astimezone().isoformat(),
                'git_head': git(root, 'rev-parse', 'HEAD').decode().strip(),
                'git_status': git(root, 'status', '--porcelain=v1', '-uall').decode(),
                'mode_policy': MODE_POLICY, 'preserved_remote_paths': list(PRESERVED), 'files': {},
                'boundary': 'Tracked working-tree source snapshot; not proof of build or running process identity.'}
    output.mkdir(parents=True)
    try:
        for name in selected:
            source, dest = root/name, output/name
            dest.parent.mkdir(parents=True, exist_ok=True)
            # Hash the staged bytes. Later source changes cannot change this transfer.
            shutil.copyfile(source, dest)
            mode = canonical_mode(dest)
            dest.chmod(mode)
            if dest.stat().st_mode & 0o777 != mode:
                raise ValueError("Staging requires POSIX file modes: "+str(dest))
            manifest['files'][name] = {'sha256': hashlib.sha256(dest.read_bytes()).hexdigest(),
                                       'size_bytes': dest.stat().st_size, 'mode': format(mode, '04o')}
        for directory in [output, *[p for p in output.rglob('*') if p.is_dir()]]:
            directory.chmod(0o755)
            if directory.stat().st_mode & 0o777 != 0o755:
                raise ValueError("Staging requires POSIX directory modes: "+str(directory))
        path = output/'deployment_manifest.json'
        path.write_text(json.dumps(manifest, ensure_ascii=False, indent=2)+'\n')
        path.chmod(0o644)
    except Exception:
        shutil.rmtree(output)
        raise
    return manifest


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--workspace', type=Path, default=Path(__file__).resolve().parents[1])
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    try:
        result = stage(args.workspace, args.output)
        print(f"Staged {len(result['files'])} files: {args.output}")
        return 0
    except (OSError, ValueError, subprocess.CalledProcessError) as error:
        print('Deployment staging failed: '+str(error))
        return 1


if __name__ == '__main__':
    raise SystemExit(main())
