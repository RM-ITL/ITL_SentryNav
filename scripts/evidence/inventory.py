"""Content snapshots. This file also runs over SSH using only the Python stdlib."""

import hashlib
import json
import os
from pathlib import Path
import stat
import sys


def signature(value):
    return (value.st_dev, value.st_ino, value.st_size, value.st_mtime_ns, value.st_ctime_ns)


def file_digest(path):
    """Reject links and detect ordinary concurrent writes while hashing."""
    descriptor = os.open(path, os.O_RDONLY | os.O_NOFOLLOW | os.O_NONBLOCK)
    with os.fdopen(descriptor, 'rb') as stream:
        before = os.fstat(stream.fileno())
        if not stat.S_ISREG(before.st_mode):
            raise ValueError(f'Not a regular file: {path}')
        digest = hashlib.sha256()
        for block in iter(lambda: stream.read(4 * 1024 * 1024), b''):
            digest.update(block)
        if signature(before) != signature(os.fstat(stream.fileno())) or signature(before) != signature(os.lstat(path)):
            raise ValueError(f'File changed during snapshot: {path}')
    return {'size_bytes': before.st_size, 'sha256': digest.hexdigest()}


def snapshot(root):
    root = Path(root).expanduser().absolute()
    if root.is_symlink() or not root.is_dir():
        raise ValueError(f'Source must be a regular directory: {root}')
    root = root.resolve()
    files, directories = {}, []

    def visit(directory):
        before = directory.stat()
        for path in sorted(directory.iterdir()):
            mode = path.lstat().st_mode
            relative = path.relative_to(root).as_posix()
            if stat.S_ISDIR(mode):
                directories.append(relative)
                visit(path)
            elif stat.S_ISREG(mode):
                files[relative] = file_digest(path)
            else:
                raise ValueError(f'Links and special files are not archival inputs: {path}')
        if signature(before) != signature(directory.stat()):
            raise ValueError(f'Directory changed during snapshot: {directory}')

    visit(root)
    content = {'files': files, 'directories': sorted(directories)}
    encoded = json.dumps(content, sort_keys=True, ensure_ascii=True, separators=(',', ':')).encode()
    return {'schema_version': 1, 'root': str(root), **content,
            'sha256': hashlib.sha256(encoded).hexdigest(),
            'total_bytes': sum(row['size_bytes'] for row in files.values())}


if __name__ == '__main__':
    try:
        print(json.dumps(snapshot(sys.argv[1]), ensure_ascii=True))
    except (OSError, ValueError) as error:
        print(str(error), file=sys.stderr)
        raise SystemExit(1)
