"""Non-blocking, retryable parameter evidence; availability is not runtime acceptance."""

from datetime import datetime
import json
import os
from pathlib import Path
import re
import signal
import subprocess
import sys
import time

import yaml

BASE_NODES = ('point_lio', 'pose_adapter', 'mid360_pipeline_node',
              'terrain_analysis', 'terrain_analysis_ext')
MODE_NODES = {
    'mapping': ('slam_toolbox', 'mapping_scan_gate'),
    'navigation': ('safety_gate', 'cmd_vel_adapter', 'sentry_bridge', 'controller_server',
                   'planner_server', 'behavior_server', 'bt_navigator', 'map_server',
                   'local_costmap/local_costmap', 'global_costmap/global_costmap'),
}
LIFECYCLE_NODES = frozenset((
    'controller_server', 'planner_server', 'behavior_server', 'bt_navigator',
    'map_server', 'local_costmap/local_costmap', 'global_costmap/global_costmap',
))
IDENTITY_PACKAGES = ('nav2_mppi_controller', 'nav2_controller', 'nav2_costmap_2d',
                     'sentry_bringup', 'sisyphus_nav', 'point_lio', 'sentry_localization', 'sentry_interfaces',
                     'sentry_config','sentry_frame_adapter','sentry_bridge','sentry_sensor_pipeline')


def stop_group(process):
    # A finished group leader may still have a CLI child. Reap the whole group.
    try:
        os.killpg(process.pid, signal.SIGKILL)
    except ProcessLookupError:
        pass


def lifecycle_dump(node, metadata_path, timeout):
    """Worker: observe state before AND after dumping, without changing lifecycle.

    Each CLI call has its own timeout. All children stay in the worker's process
    group so the recorder can cancel the entire query. Never start a ROS daemon.
    State logs are separate from stdout, which remains the original parameter dump.
    """
    def state():
        row = {'started_at': datetime.now().astimezone().isoformat()}
        try:
            result = subprocess.run(['ros2', 'lifecycle', 'get', '--no-daemon', node],
                                    stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                                    text=True, timeout=timeout)
            row.update(exit_code=result.returncode, output=result.stdout)
            match = re.fullmatch(r'(inactive|active) \[([23])\]\s*', result.stdout)
            row['configured'] = result.returncode == 0 and bool(match) and (
                (match[1], match[2]) in (('inactive', '2'), ('active', '3')))
        except subprocess.TimeoutExpired:
            row.update(configured=False, error='lifecycle query timed out')
        row['finished_at'] = datetime.now().astimezone().isoformat()
        return row

    metadata = {'before': state()}
    try:
        result = subprocess.run(['ros2', 'param', 'dump', '--no-daemon', node],
                                stderr=subprocess.STDOUT, timeout=timeout)
        code = result.returncode
    except subprocess.TimeoutExpired:
        code = 124
    metadata['after'] = state()
    Path(metadata_path).write_text(json.dumps(metadata, ensure_ascii=False, indent=2)+'\n')
    return code


def configured_dump(path):
    try:
        metadata = json.loads(path.with_suffix('.lifecycle.json').read_text())
        return all(metadata[phase]['configured'] is True for phase in ('before', 'after'))
    except (OSError, ValueError, KeyError, TypeError):
        return False


def valid_parameters(path):
    """ros2 CLI can print 'Node not found' without a useful parameter mapping."""
    try:
        data = yaml.safe_load(path.read_text())
        return isinstance(data, dict) and any(
            isinstance(value, dict) and isinstance(value.get('ros__parameters'), dict)
            and bool(value['ros__parameters']) for value in data.values())
    except (OSError, yaml.YAMLError):
        return False


class SnapshotTasks:
    """Retry absent nodes without blocking capture or overwriting good evidence.

    Every attempt is retained. Lifecycle nodes retry until a valid, saved dump
    is bracketed by inactive/active observations; early YAML is still retained.
    This is configuration evidence, not a health check or a dynamic-parameter log.
    """

    def __init__(self, directory, timeout, mode='mapping', retry_interval=5.0, max_inflight=4):
        self.directory = Path(directory)
        self.attempt_dir = self.directory/'snapshot_attempts'
        self.attempt_dir.mkdir()
        self.timeout, self.retry_interval = timeout, retry_interval
        self.max_inflight = max_inflight
        self.closed = False
        self.tasks, self.results, self.attempts, self.next_try = {}, {}, {}, {}
        self.lifecycle_names = set()
        self.commands = {'node_list': ['ros2', 'node', 'list', '--no-daemon']}
        for node in BASE_NODES + MODE_NODES[mode]:
            name = 'params_'+node.replace('/', '_')
            self.commands[name] = ['ros2', 'param', 'dump', '--no-daemon', '/'+node]
            if node in LIFECYCLE_NODES:
                self.lifecycle_names.add(name)
        self.poll()

    def poll(self, close=False):
        from sentry_config.query_lease import acquire, release
        if not hasattr(self, '_lease'):self._lease=None
        if not close and self._lease is None:
            self._lease=acquire()
            if self._lease is None:
                for name in self.commands:
                    self.results.setdefault(name,{'完成':False,'有效':False,'尝试次数':0,
                        '错误':'同域参数取证被占用，本项尚未发起查询'})
                return
        try:return self._poll(close)
        finally:
            if close or not self.tasks:
                release(self._lease);self._lease=None

    def _poll(self, close=False):
        if close:
            self.closed = True
        now = time.monotonic()
        finished, errors = [], []
        # Reap every eligible process BEFORE touching any snapshot destination.
        # In particular, a disk failure in close cannot leave another query alive.
        for name, (process, output, path, deadline, started) in list(self.tasks.items()):
            timed_out = process.poll() is None and (close or now >= deadline)
            if timed_out or process.poll() is not None:
                row = {
                    '退出码': None, '超时或录制已结束': timed_out, '有效': False,
                    '配置后快照': False, '已保存': False, '完成': False,
                    '尝试次数': self.attempts[name], 'started_at': started,
                    'finished_at': datetime.now().astimezone().isoformat(),
                    'attempt_file': str(path.relative_to(self.directory)),
                    'retained_snapshot': self.results.get(name, {}).get('retained_snapshot'),
                }
                self.results[name] = row
                try:
                    stop_group(process)
                    row['退出码'] = process.wait()
                except OSError as error:
                    row['错误'] = str(error)
                    errors.append(f'{name}: {error}')
                finally:
                    try:
                        output.close()
                    except OSError as error:
                        row['错误'] = str(error)
                        errors.append(f'{name}: {error}')
                    finally:
                        del self.tasks[name]
                self.next_try[name] = now+self.retry_interval
                finished.append((name, path, row))
        for name, path, row in finished:
            try:
                row['有效'] = row['退出码'] == 0 and not row['超时或录制已结束'] and (
                    not name.startswith('params_') or valid_parameters(path))
                lifecycle = name in self.lifecycle_names
                row['配置后快照'] = row['有效'] and lifecycle and configured_dump(path)
                if lifecycle:
                    row['lifecycle_file'] = str(path.with_suffix('.lifecycle.json').relative_to(self.directory))
                if row['有效'] and '错误' not in row:
                    destination = self.directory/(name+path.suffix)
                    temporary = destination.with_suffix(destination.suffix+'.tmp')
                    temporary.write_bytes(path.read_bytes())
                    temporary.replace(destination)
                    row['已保存'] = True
                    row['完成'] = not lifecycle or row['配置后快照']
                    row['retained_snapshot'] = {
                        'file': destination.name, 'attempt_file': row['attempt_file'],
                        'configured': row['配置后快照'], 'finished_at': row['finished_at'],
                    }
            except OSError as error:
                row['错误'] = str(error)
                errors.append(f'{name}: {error}')
        if errors:
            raise OSError('Snapshot processing failed: '+'; '.join(errors))
        if self.closed:
            return
        # Yield domain ownership between batches so readiness/capture can run.
        if finished and not self.tasks:
            return
        # New/less-tried nodes go first: absent early nodes must not starve later ones.
        for name in sorted(self.commands, key=lambda n: (self.attempts.get(n, 0), self.next_try.get(n, 0))):
            command = self.commands[name]
            if len(self.tasks) >= self.max_inflight:
                break
            if name in self.tasks or self.results.get(name, {}).get('完成'):
                continue
            if now < self.next_try.get(name, 0):
                continue
            self.attempts[name] = self.attempts.get(name, 0)+1
            suffix = '.yaml' if name.startswith('params_') else '.txt'
            path = self.attempt_dir/(name+f'.{self.attempts[name]:03d}'+suffix)
            query_timeout = self.timeout
            if name in self.lifecycle_names:
                command = [sys.executable, str(Path(__file__).resolve()), '--lifecycle-dump',
                           command[-1], str(path.with_suffix('.lifecycle.json')), str(self.timeout)]
                query_timeout = 3*self.timeout+1.0
            try:
                output = path.open('w')
                try:
                    process = subprocess.Popen(command, stdout=output, stderr=subprocess.STDOUT,
                                               start_new_session=True)
                except OSError:
                    output.close()
                    raise
                self.tasks[name] = (process, output, path, now+query_timeout,
                                    datetime.now().astimezone().isoformat())
            except OSError:
                self.poll(close=True)
                raise


def save_runtime_identity(repo, directory):
    """Record source and installed identities separately, including non-Git deployments."""
    import hashlib
    import shutil
    import xml.etree.ElementTree as ET

    repo, directory = Path(repo), Path(directory)
    sources = [repo/'SOURCE_LOCK.json', repo/'deploy_provenance.txt',
               repo/'deployment_manifest.json', repo/'scripts/record_real_evidence.py',
               repo/'scripts/evidence_snapshots.py', repo/'scripts/new_sentry_trial.py',
               repo/'src/sentry_bringup/launch/competition.launch.py',
               repo/'src/sisyphus_nav/launch/sisyphus_bringup.launch.py']
    sources += [repo/'src/sentry_interfaces/msg/HealthState.msg',
                repo/'src/sentry_bringup/scripts/health_state_contract.py']
    sources += sorted((repo/'src/sisyphus_nav/config').glob('*.yaml'))
    sources += sorted((repo/'config').rglob('*.yaml'))
    sources += sorted((repo/'config').rglob('*.json'))
    sources += sorted((repo/'src/sentry_localization/config').glob('*.yaml'))
    sources += sorted((repo/'src/sentry_config/sentry_config').glob('*.py'))
    sources += sorted((repo/'src/sentry_bringup/sentry_bringup').glob('*.py'))
    def fingerprint(path):
        return {'path': str(path), 'resolved_path': str(path.resolve()),
                'size_bytes': path.stat().st_size,
                'sha256': hashlib.sha256(path.read_bytes()).hexdigest()}
    result = {'schema_version': 2, 'recorded_at': datetime.now().astimezone().isoformat(),
              'source_files': [], 'installed_packages': {}, 'errors': [],
              'boundary': 'Source hashes do not prove which binary is running; installed hashes '
                          'identify the recorder environment, not a remote machine or process.'}
    for path in sources:
        if path.is_file():
            result['source_files'].append(fingerprint(path))
    # Retain deployment manifests verbatim, rather than only their digest.
    for name in ('deploy_provenance.txt', 'deployment_manifest.json'):
        if (repo/name).is_file():
            shutil.copyfile(repo/name, directory/('captured_'+name))
    try:
        from ament_index_python.packages import get_package_prefix
        for package in IDENTITY_PACKAGES:
            try:
                prefix = Path(get_package_prefix(package))
                manifest = prefix/'share'/package/'package.xml'
                row = {'prefix': str(prefix), 'package_xml': fingerprint(manifest),
                       'version': ET.parse(manifest).getroot().findtext('version'), 'files': []}
                if package == 'nav2_mppi_controller':
                    candidates = list((prefix/'lib').glob('*mppi*.so*'))
                elif package == 'nav2_controller':
                    candidates = list((prefix/'lib').glob('*controller_server*.so*'))
                elif package == 'nav2_costmap_2d':
                    candidates = list((prefix/'lib').glob('*costmap*.so*'))
                elif package == 'sentry_interfaces':
                    candidates = list((prefix/'share'/package/'msg').glob('*'))
                    candidates += list((prefix/'lib').glob('*sentry_interfaces*.so*'))
                else:
                    candidates = list((prefix/'lib'/package).glob('*'))
                    candidates += list((prefix/'share'/package/'config').glob('*.yaml'))
                    candidates += list(prefix.glob('local/lib/python*/dist-packages/'+package+'/*.py'))
                    if package=='sentry_config':candidates += list((prefix/'share'/package/'config').rglob('*.yaml'))
                for path in sorted(candidates):
                    if path.is_file():
                        row['files'].append(fingerprint(path))
                result['installed_packages'][package] = row
            except (LookupError, OSError, ET.ParseError) as error:
                result['errors'].append(f'{package}: {error}')
    except ImportError as error:
        result['errors'].append(str(error))
    (directory/'runtime_identity.json').write_text(
        json.dumps(result, ensure_ascii=False, indent=2)+'\n')


if __name__ == '__main__':
    import argparse
    parser = argparse.ArgumentParser(description='Internal lifecycle parameter capture worker')
    parser.add_argument('--lifecycle-dump', required=True, metavar='NODE')
    parser.add_argument('metadata_path')
    parser.add_argument('timeout', type=float)
    args = parser.parse_args()
    raise SystemExit(lifecycle_dump(args.lifecycle_dump, args.metadata_path, args.timeout))
