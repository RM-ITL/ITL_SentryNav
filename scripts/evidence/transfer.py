"""Recoverable transfers into a dedicated archive; source data is never removed."""

from contextlib import contextmanager
import fcntl
import json
import os
from pathlib import Path
import re
import shlex
import signal
import subprocess
import tempfile

from .inventory import snapshot
from .report import assess, read_json


def fsync_directory(path):
    descriptor = os.open(path, os.O_RDONLY | os.O_DIRECTORY)
    try:
        os.fsync(descriptor)
    finally:
        os.close(descriptor)


def write_json(path, value):
    """Publish a complete report without following an existing report symlink."""
    path = Path(path)
    temporary = None
    try:
        with tempfile.NamedTemporaryFile(mode='w', dir=path.parent, prefix='.' + path.name,
                                         suffix='.tmp', delete=False) as stream:
            temporary = Path(stream.name)
            json.dump(value, stream, ensure_ascii=False, indent=2, allow_nan=False)
            stream.write('\n')
            stream.flush()
            os.fsync(stream.fileno())
        os.replace(temporary, path)
        fsync_directory(path.parent)
    finally:
        if temporary is not None:
            temporary.unlink(missing_ok=True)


def run(command, *, timeout, input_data=None):
    """Own and reap the subprocess group on timeout, interruption or normal exit."""
    process = subprocess.Popen(command, stdin=subprocess.PIPE if input_data is not None else subprocess.DEVNULL,
                               stdout=subprocess.PIPE, stderr=subprocess.PIPE, start_new_session=True)
    try:
        stdout, stderr = process.communicate(input_data, timeout=timeout)
        if process.returncode:
            raise RuntimeError(f'Command failed ({process.returncode}): {stderr.decode(errors="replace").strip()}')
        return stdout
    finally:
        try:
            os.killpg(process.pid, signal.SIGKILL)
        except ProcessLookupError:
            pass
        process.wait()


class Source:
    def __init__(self, path, *, host=None, port=22, timeout=1800):
        if host is not None and not re.fullmatch(r'(?:[A-Za-z0-9_][A-Za-z0-9_.-]*@)?[A-Za-z0-9][A-Za-z0-9_.-]*', host):
            raise ValueError('Host must be a plain [user@]hostname or IPv4 address')
        if not 1 <= port <= 65535:
            raise ValueError('SSH port must be 1..65535')
        self.path, self.host, self.timeout = str(path), host, timeout
        self.ssh = ['ssh', '-o', 'BatchMode=yes', '-o', 'ConnectTimeout=10', '-p', str(port)]

    def inventory(self):
        if self.host is None:
            return snapshot(self.path)
        script = Path(__file__).with_name('inventory.py').read_bytes()
        command = self.ssh + ['--', self.host, 'python3 - ' + shlex.quote(self.path)]
        result = json.loads(run(command, timeout=self.timeout, input_data=script))
        if (not isinstance(result, dict) or result.get('schema_version') != 1 or
                not isinstance(result.get('files'), dict) or not Path(result['root']).is_absolute()):
            raise ValueError('Invalid remote inventory')
        return result

    def copy(self, inventory, staging, partial):
        origin = inventory['root'].rstrip('/') + '/'
        command = ['rsync', '--recursive', '--times', '--checksum', '--perms', '--chmod=D755,F644',
                   '--protect-args', '--partial', '--partial-dir=' + str(partial), '--timeout=60']
        if self.host:
            command += ['-e', shlex.join(self.ssh)]
            origin = self.host + ':' + origin
        command += ['--', origin, str(staging) + '/']
        run(command, timeout=self.timeout)


@contextmanager
def archive_lock(root):
    path = root / '.transfer.lock'
    descriptor = os.open(path, os.O_CREAT | os.O_RDWR | os.O_NOFOLLOW, 0o600)
    try:
        try:
            fcntl.flock(descriptor, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            raise ValueError('Another transfer owns this archive') from None
        yield
    finally:
        os.close(descriptor)


def transfer(source, destination, *, mode=None):
    """Resume only the same frozen source identity; preserve incomplete evidence too.

    Returns transport and assessment separately. A COMPLETE transfer can contain
    a failed experiment; neither status authorizes removal of source data.
    """
    root = Path(destination).expanduser().absolute()
    if root.is_symlink():
        raise ValueError('Archive directory cannot be a symlink')
    root = root.resolve()
    before = source.inventory()
    if source.host is None:
        original = Path(before['root'])
        if root.is_relative_to(original) or original.is_relative_to(root):
            raise ValueError('Archive and source must not contain each other')
    identity = {'host': source.host, 'root': before['root'], 'sha256': before['sha256']}
    root.mkdir(parents=True, exist_ok=True)
    with archive_lock(root):
        ledger_path = root / 'transfer.json'
        ledger = {'schema_version': 1, 'source': identity, 'state': 'COPYING',
                  'source_preserved': True, 'boundary': 'Complete transfer is not experiment acceptance.'}
        if ledger_path.exists() or ledger_path.is_symlink():
            previous = read_json(ledger_path)
            if previous.get('schema_version') != 1 or previous.get('source') != identity:
                raise ValueError('Archive belongs to different or changed source data; use a new destination')
        elif set(p.name for p in root.iterdir()) != {'.transfer.lock'}:
            raise ValueError('Destination is not an empty dedicated archive')
        write_json(ledger_path, ledger)
        write_json(root / 'source_inventory.json', before)
        staging, final, partial = root / 'incoming', root / 'data', root / 'partial'
        for path in (staging, final, partial):
            if path.is_symlink() or (path.exists() and not path.is_dir()):
                raise ValueError(f'Archive component must be a regular directory: {path}')
        try:
            if final.exists():
                copied = snapshot(final)
                if copied['sha256'] != before['sha256']:
                    raise ValueError('Final archive has changed; refusing to overwrite it')
            else:
                staging.mkdir(exist_ok=True)
                source.copy(before, staging, partial)
                copied = snapshot(staging)
                if copied['sha256'] != before['sha256']:
                    raise ValueError('Transferred file set or content differs from source snapshot')
            after = source.inventory()
            if after['sha256'] != before['sha256']:
                raise ValueError('Source changed during transfer; retained incoming data is not finalized')
            if not final.exists():
                # rsync closed its output; sync every file before publishing the directory.
                for name in copied['files']:
                    with (staging / name).open('rb') as stream:
                        os.fsync(stream.fileno())
                for name in sorted(copied['directories'], key=lambda n: n.count('/'), reverse=True):
                    fsync_directory(staging / name)
                fsync_directory(staging)
                staging.rename(final)
                fsync_directory(root)
            # Assessment writes only beside data/, never into the copied experiment.
            copied['root'] = str(final)
            assessment = assess(final, mode, inventory=copied)
            write_json(root / 'assessment.json', assessment)
            ledger.update(state='COMPLETE', transfer_verified=True, assessment_passed=assessment['passed'],
                          content_complete=assessment['content_complete'], mode_usable=assessment['mode_usable'])
            write_json(ledger_path, ledger)
            return ledger, assessment
        except BaseException as error:
            ledger.update(state='INTERRUPTED' if isinstance(error, (KeyboardInterrupt, InterruptedError)) else 'FAILED',
                          error=str(error), transfer_verified=False)
            try:
                write_json(ledger_path, ledger)
            except OSError:
                pass  # Preserve the last durable ledger and all data on a full disk.
            raise
