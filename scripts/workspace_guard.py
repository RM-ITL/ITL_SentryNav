#!/usr/bin/env python3
"""Cooperative runtime/maintenance exclusion for one Linux workspace.

No ROS, SSH, process signals, or automatic recovery. first-trial holds a shared
lease; nav.sh sync/build holds an exclusive lease around the actual command.
Legacy/orphan processes are checked through /proc before mutation. Direct tools
which do not take the lease can still race that check: this is an operator guard,
not a security boundary or an atomic deployment system.

This stdlib-only file may be sent as fixed bytes to an older remote workspace.
It deliberately does not depend on __file__ or any installed project module.
"""
import argparse
import fcntl
import json
import os
from pathlib import Path
import stat
import subprocess
import sys
from datetime import datetime

LOCK_NAME = '.workspace_guard.lock'
PENDING_NAME = '.maintenance_pending.json'


def _inside(value, root):
    if not value or not os.path.isabs(value):
        return False
    path = Path(value.removesuffix(' (deleted)'))
    return path.is_relative_to(root) or path.resolve().is_relative_to(root)


def _stat_fields(path):
    fields = path.read_text().rpartition(') ')[2].split()
    if len(fields) < 20:
        raise ValueError('Malformed process stat: ' + str(path))
    return fields[0], int(fields[1]), int(fields[19])  # state, parent, start ticks


def _ancestors(proc_root):
    result = set()
    pid = os.getpid()
    while pid > 0 and pid not in result:
        result.add(pid)
        try:
            _, pid, _ = _stat_fields(proc_root / str(pid) / 'stat')
        except (OSError, ValueError):
            break
    return result


def process_reason(root, executable, arguments, cwd, environment):
    """Classify bindings, not substrings of names or arbitrary shell command text."""
    artifacts = [root / name for name in ('install', 'build', 'src')]
    if any(_inside(executable, path) for path in artifacts):
        return 'workspace executable'
    if _inside(cwd, root / 'build'):
        return 'workspace build process'
    if not arguments:
        return None
    # Python/shebang executables keep their source binding in argv, not /proc/exe.
    candidates = arguments[:1]
    name = Path(executable or arguments[0]).name
    if name.startswith(('python', 'bash', 'sh', 'zsh')):
        for value in arguments[1:]:
            if value in ('-c', '-m'):
                break
            if value.startswith('-'):
                continue
            candidates.append(value)
            break
    for value in candidates:
        absolute = str(Path(cwd) / value) if cwd and not os.path.isabs(value) else value
        if any(_inside(absolute, path) for path in [*artifacts, root / 'scripts']):
            return 'workspace script'
        if absolute == str(root / 'nav.sh'):
            return 'workspace nav entry'
    # System Nav2 executables are bound by their fixed ROS parameter files.
    if '--ros-args' in arguments:
        for value in arguments:
            value = value.partition(':=')[2] if ':=' in value else value
            if _inside(value, root):
                return 'workspace ROS arguments'
    prefixes = ('AMENT_PREFIX_PATH', 'COLCON_PREFIX_PATH', 'PYTHONPATH', 'LD_LIBRARY_PATH')
    bound = _inside(cwd, root) or any(
        _inside(value, root)
        for key in prefixes for value in environment.get(key, '').split(os.pathsep))
    is_ros_cli = any(Path(value).name == 'ros2' for value in arguments[:3])
    if bound and is_ros_cli and any(value in ('launch', 'run', 'bag') for value in arguments[1:4]):
        return 'workspace ROS entry'
    if bound and '-m' in arguments and name.startswith('python'):
        index = arguments.index('-m') + 1
        if index < len(arguments) and arguments[index].startswith(('sentry_', 'nav2_', 'rclpy')):
            return 'workspace Python ROS module'
    if bound and (name in ('colcon', 'cmake', 'make', 'ninja') or 'colcon' in [Path(v).name for v in arguments[:2]]):
        return 'workspace build entry'
    return None


def _potential_runtime(arguments, executable=''):
    names = [Path(value).name for value in arguments[:2]]
    return ('--ros-args' in arguments or '/opt/ros/' in executable or
            any(name.startswith(('python', 'sentry_', 'nav2_', 'pointlio', 'component_container'))
                or name in ('ros2', 'colcon', 'cmake', 'make', 'ninja', 'bash', 'sh', 'zsh')
                for name in names))


def active_processes(root, proc_root=Path('/proc')):
    """Check ordinary same-user ROS/source bindings, not every desktop helper.

    Protected unrelated session helpers (e.g. sd-pam) need not be ptrace-readable.
    A bound or potentially ROS/interpreter process that cannot be inspected is
    refused, not silently treated as idle. Opaque argv spoofing, other users and
    containers are outside this cooperative guard's contract.
    """
    proc_root = Path(proc_root)
    if not (proc_root / str(os.getpid()) / 'stat').is_file():
        raise RuntimeError('/proc is unavailable; cannot verify workspace inactivity')
    excluded = _ancestors(proc_root)
    found = []
    for entry in proc_root.iterdir():
        if not entry.name.isdigit() or int(entry.name) in excluded:
            continue
        try:
            # The workspace and cooperative lock are owned by the deployment user.
            # This check does not claim to inventory containers or other users.
            if entry.stat().st_uid != os.geteuid():
                continue
            state, _, start = _stat_fields(entry / 'stat')
            if state == 'Z':
                continue
            argv = (entry / 'cmdline').read_bytes().decode(errors='replace').rstrip('\0').split('\0')
            if not argv or not argv[0]:
                continue
            executable = argv[0]
            try:
                executable = os.readlink(entry / 'exe')
                cwd = os.readlink(entry / 'cwd')
                raw_env = (entry / 'environ').read_bytes().decode(errors='replace').split('\0')
            except PermissionError:
                if (process_reason(root, executable, argv, '', {}) or
                        _potential_runtime(argv, executable)):
                    raise  # An uninspectable potential runtime is NOT an idle workspace.
                continue  # Unrelated protected desktop/session helper, outside scope.
            environment = dict(value.split('=', 1) for value in raw_env if '=' in value)
            reason = process_reason(root, executable, argv, cwd, environment)
            _, _, after = _stat_fields(entry / 'stat')
            if after != start:
                raise RuntimeError('Process identity changed during inspection: ' + entry.name)
            if reason:
                found.append({'pid': int(entry.name), 'start_ticks': start,
                              'executable': executable, 'reason': reason})
        except (FileNotFoundError, ProcessLookupError):
            continue  # Exited during observation; no signal or stale-PID action follows.
        except (OSError, ValueError) as error:
            raise RuntimeError('Cannot inspect same-user process ' + entry.name + ': ' + str(error)) from error
    return sorted(found, key=lambda row: row['pid'])


class WorkspaceLease:
    def __init__(self, root, *, maintenance=False):
        self.root = Path(root).resolve(strict=True)
        self.maintenance = maintenance
        self.fd = None
        self.directory = self.root / 'outputs'
        self.pending = self.directory / PENDING_NAME

    def __enter__(self):
        if not self.root.is_dir() or self.root == Path('/'):
            raise RuntimeError('An explicit workspace directory is required')
        self.directory.mkdir(exist_ok=True)
        if self.directory.is_symlink() or not self.directory.is_dir():
            raise RuntimeError('Workspace outputs must be a real directory')
        try:
            self.fd = os.open(self.directory / LOCK_NAME,
                              os.O_RDWR | os.O_CREAT | os.O_NOFOLLOW | os.O_NONBLOCK, 0o600)
            record = os.fstat(self.fd)
            if not stat.S_ISREG(record.st_mode) or record.st_uid != os.geteuid():
                raise RuntimeError('Workspace lease must be a regular file owned by this user')
            try:
                fcntl.flock(self.fd, (fcntl.LOCK_EX if self.maintenance else fcntl.LOCK_SH) | fcntl.LOCK_NB)
            except BlockingIOError as error:
                raise RuntimeError('工作区正在运行或维护，拒绝并发操作；不会自动停栈') from error
            if not self.maintenance and (self.pending.exists() or self.pending.is_symlink()):
                raise RuntimeError('工作区维护未完成，拒绝 first-trial；检查失败记录后重新同步/完整 build：' + str(self.pending))
            return self
        except BaseException:
            self.close()
            raise

    def close(self):
        if self.fd is not None:
            # No LOCK_UN: a launched child may still own this same open-file lease.
            os.close(self.fd)
            self.fd = None

    def __exit__(self, *args):
        self.close()

    def mark_pending(self, operation):
        data = {'schema_version': 1, 'workspace': str(self.root), 'operation': operation,
                'started_at': datetime.now().astimezone().isoformat(), 'pid': os.getpid(),
                'boundary': 'Incomplete maintenance; not a deployment rollback or vehicle safety receipt.'}
        fd = os.open(self.pending, os.O_WRONLY | os.O_CREAT | os.O_NOFOLLOW | os.O_NONBLOCK, 0o600)
        try:
            if not stat.S_ISREG(os.fstat(fd).st_mode):
                raise RuntimeError('Maintenance marker must be a regular file')
            os.ftruncate(fd, 0)
            with os.fdopen(fd, 'w', closefd=False) as stream:
                json.dump(data, stream, ensure_ascii=False)
                stream.write('\n')
                stream.flush()
                os.fsync(fd)
            directory = os.open(self.directory, os.O_RDONLY | os.O_DIRECTORY)
            try:
                os.fsync(directory)
            finally:
                os.close(directory)
        finally:
            os.close(fd)

    def finish(self):
        if self.pending.is_symlink() or not self.pending.is_file():
            raise RuntimeError('Maintenance marker missing/replaced; refusing to certify completion')
        self.pending.unlink()
        directory = os.open(self.directory, os.O_RDONLY | os.O_DIRECTORY)
        try:
            os.fsync(directory)
        finally:
            os.close(directory)


def maintain(root, operation, command):
    if not command:
        raise ValueError('A maintenance command is required')
    with WorkspaceLease(root, maintenance=True) as lease:
        blockers = active_processes(lease.root)
        if blockers:
            raise RuntimeError('目标工作区仍有进程，拒绝维护（不发送信号）：' + json.dumps(blockers, ensure_ascii=False))
        lease.mark_pending(operation)
        # Inherit the lease into the command: killing this supervisor cannot free
        # it while the command is still running. Never capture rsync protocol stdout.
        result = subprocess.run(command, pass_fds=(lease.fd,), check=False)
        code = result.returncode if result.returncode >= 0 else 128 - result.returncode
        if code == 0 and operation == 'build':
            lease.finish()
        else:
            print('维护标记保留：完整 build 与配置检查成功前禁止 first-trial：' + str(lease.pending), file=sys.stderr)
        return code


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--workspace', required=True, type=Path)
    parser.add_argument('--operation', required=True, choices=('sync', 'build', 'partial-build'))
    parser.add_argument('command', nargs=argparse.REMAINDER)
    args = parser.parse_args()
    command = args.command[1:] if args.command[:1] == ['--'] else args.command
    try:
        return maintain(args.workspace, args.operation, command)
    except (OSError, ValueError, RuntimeError) as error:
        print('Workspace maintenance refused: ' + str(error), file=sys.stderr)
        return 1


if __name__ == '__main__':
    raise SystemExit(main())
