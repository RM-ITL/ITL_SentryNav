"""Non-blocking, retryable parameter evidence; availability is not runtime acceptance."""

from datetime import datetime
import json
import os
from pathlib import Path
import signal
import subprocess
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


def stop_group(process):
    if process.poll() is None:
        try:
            os.killpg(process.pid, signal.SIGKILL)
        except ProcessLookupError:
            pass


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

    Every attempt is retained. The top-level YAML is promoted only after a valid
    dump. Snapshots describe parameter availability, not activation or health.
    """

    def __init__(self, directory, timeout, mode='mapping', retry_interval=5.0, max_inflight=4):
        self.directory = Path(directory)
        self.attempt_dir = self.directory/'snapshot_attempts'
        self.attempt_dir.mkdir()
        self.timeout, self.retry_interval = timeout, retry_interval
        self.max_inflight = max_inflight
        self.tasks, self.results, self.attempts, self.next_try = {}, {}, {}, {}
        self.commands = {'node_list': ['ros2', 'node', 'list', '--no-daemon']}
        for node in BASE_NODES + MODE_NODES[mode]:
            self.commands['params_'+node.replace('/', '_')] = ['ros2', 'param', 'dump', '/'+node]
        self.poll()

    def poll(self, close=False):
        now = time.monotonic()
        for name, (process, output, path, deadline, started) in list(self.tasks.items()):
            timed_out = process.poll() is None and (close or now >= deadline)
            if timed_out:
                stop_group(process)
            if timed_out or process.poll() is not None:
                code = process.wait()
                output.close()
                valid = code == 0 and (not name.startswith('params_') or valid_parameters(path))
                self.results[name] = {
                    '退出码': code, '超时或录制已结束': timed_out, '有效': valid,
                    '尝试次数': self.attempts[name], 'started_at': started,
                    'finished_at': datetime.now().astimezone().isoformat(),
                    'attempt_file': str(path.relative_to(self.directory)),
                }
                if valid:
                    destination = self.directory/(name+path.suffix)
                    temporary = destination.with_suffix(destination.suffix+'.tmp')
                    temporary.write_bytes(path.read_bytes())
                    temporary.replace(destination)
                self.next_try[name] = now+self.retry_interval
                del self.tasks[name]
        if close:
            return
        # New/less-tried nodes go first: absent early nodes must not starve later ones.
        for name in sorted(self.commands, key=lambda n: (self.attempts.get(n, 0), self.next_try.get(n, 0))):
            command = self.commands[name]
            if len(self.tasks) >= self.max_inflight:
                break
            if name in self.tasks or self.results.get(name, {}).get('有效'):
                continue
            if now < self.next_try.get(name, 0):
                continue
            self.attempts[name] = self.attempts.get(name, 0)+1
            suffix = '.yaml' if name.startswith('params_') else '.txt'
            path = self.attempt_dir/(name+f'.{self.attempts[name]:03d}'+suffix)
            try:
                output = path.open('w')
                try:
                    process = subprocess.Popen(command, stdout=output, stderr=subprocess.STDOUT,
                                               start_new_session=True)
                except OSError:
                    output.close()
                    raise
                self.tasks[name] = (process, output, path, now+self.timeout,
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
    sources += sorted((repo/'src/sisyphus_nav/config').glob('*.yaml'))
    sources += sorted((repo/'src/sentry_localization/config').glob('*.yaml'))
    def fingerprint(path):
        return {'path': str(path), 'resolved_path': str(path.resolve()),
                'size_bytes': path.stat().st_size,
                'sha256': hashlib.sha256(path.read_bytes()).hexdigest()}
    result = {'recorded_at': datetime.now().astimezone().isoformat(),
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
        for package in ('nav2_mppi_controller', 'nav2_controller', 'nav2_costmap_2d',
                        'sentry_bringup', 'sisyphus_nav', 'point_lio', 'sentry_localization'):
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
                else:
                    candidates = list((prefix/'lib'/package).glob('*'))
                    candidates += list((prefix/'share'/package/'config').glob('*.yaml'))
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
