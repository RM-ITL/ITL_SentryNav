"""Installed configuration application: explicit data graph, no source imports/writes.

@5 owns the full functional resource graph. Older tuning syntaxes keep their
explicit reference boundaries and obtain only undeclared data from the factory.
All consumers use the same InputSnapshot. No cache, rebuild or install mutation.
"""
import copy
import math
from pathlib import Path

from .core import load_yaml
from .data import TuningSource
from .plan import InputSnapshot, canonical
from . import layout, nav2gen

ENTRIES = frozenset(('first_trial/navigation', 'first_trial/mapping', 'standalone_frame',
                     'simulation', 'production_sim'))
TOPICS = frozenset(('/sensor/mid360/health', '/localization/status', '/odom', '/terrain_map',
                    '/terrain_map_ext', '/mapping/scan', '/map', '/local_costmap/costmap_raw',
                    '/global_costmap/costmap_raw', '/safety_gate/status',
                    '/sentry_frame_adapter/status', '/sentry_bridge/status'))
SECTIONS = {
    'preparation': ('timeout_s', 'xacro_timeout_s'),
    'startup': ('timeout_s', 'guard_window_s', 'readiness_timeout_s', 'capture_timeout_s',
                'capture_request_timeout_s', 'capture_exit_grace_s', 'compare_timeout_s',
                'release_request_timeout_s', 'stop_grace_s'),
    'readiness': ('sample_window_s', 'query_timeout_s', 'query_start_delay_s', 'clock_timeout_s',
                  'lease_timeout_s', 'probe_extra_s', 'probe_stop_s', 'probe_kill_wait_s',
                  'healthy_for_s', 'ready_for_s', 'tf_max_age_s', 'mapping_min_messages',
                  'mapping_min_advances', 'mapping_min_ranges', 'topics'),
}
NONNEGATIVE = frozenset(('guard_window_s', 'capture_exit_grace_s', 'query_start_delay_s',
                         'healthy_for_s', 'ready_for_s', 'tf_max_age_s', 'probe_extra_s'))


def validate_settings(settings):
    if not isinstance(settings, dict) or set(settings) != {'schema_version', 'profiles', 'requests', *SECTIONS}:
        raise ValueError('Invalid application configuration fields')
    if type(settings['schema_version']) is not int or settings['schema_version'] != 1:
        raise ValueError('Unsupported application configuration version')
    for name in ('profiles', 'requests'):
        if not isinstance(settings[name], dict) or set(settings[name]) - ENTRIES:
            raise ValueError('Unknown application entry in ' + name)
    for entry, profile in settings['profiles'].items():
        if type(profile) is not str or not profile:
            raise ValueError('Invalid application profile: ' + entry)
    allowed_requests = {'world', 'robot_radius', 'device', 'tag_filter', 'self_filter', 'map',
                        'mount', 'legacy_validation'}
    for entry, request in settings['requests'].items():
        if not isinstance(request, dict) or set(request) - allowed_requests:
            raise ValueError('Unknown application request field: ' + entry)
    for section, fields in SECTIONS.items():
        values = settings[section]
        if not isinstance(values, dict) or set(values) != set(fields):
            raise ValueError('Incomplete/unknown application fields: ' + section)
        for name, value in values.items():
            if name == 'topics':
                continue
            if name.startswith('mapping_min_'):
                if type(value) is not int or not 1 <= value <= 2**31-1:
                    raise ValueError(name + ': expected positive int32 sample count')
            elif (type(value) is not float or not math.isfinite(value) or
                  (value < 0 if name in NONNEGATIVE else value <= 0) or value >= 2**63 / 1e9):
                raise ValueError(name + ': invalid finite/representable time budget')
    topics = settings['readiness']['topics']
    if not isinstance(topics, dict) or set(topics) != TOPICS:
        raise ValueError('Readiness topic coverage mismatch')
    for topic, limits in topics.items():
        if not isinstance(limits, list) or len(limits) != 2:
            raise ValueError('Expected [minimum_hz, maximum_age_s]: ' + topic)
        for index, value in enumerate(limits):
            if value is None and topic == '/map':
                continue
            if type(value) is not float or not math.isfinite(value) or value < 0:
                raise ValueError('Invalid readiness topic budget: ' + topic)
    r = settings['readiness']
    if r['sample_window_s'] < max(r['healthy_for_s'], r['ready_for_s'], r['query_start_delay_s']):
        raise ValueError('Sampling window cannot contain the configured continuous-health/query interval')
    if r['mapping_min_messages'] <= r['mapping_min_advances']:
        raise ValueError('Map advances require more messages than advances')
    return settings


def frozen_settings(plan):
    from .resources import resource_payloads
    raw = resource_payloads(plan.document['resources']).get('resources/application')
    if raw is None:
        raise ValueError('Plan has no frozen application settings; recompile with current implementation')
    return validate_settings(load_yaml(raw.decode()))


class Application:
    def __init__(self, source, factory_root):
        self.source, self.snapshot = source, source.snapshot
        self.full = source.repository.version == 5
        if self.full and source.repository.native:
            raise ValueError('tuning@5 resources cannot mix legacy native declarations; choose one explicit data owner')
        self.root = source.path.parent if self.full else Path(factory_root)
        self.layout = (layout.load_layout(self.root, self.snapshot, prefix='application_layout',
                                         manifest=source.repository.resources) if self.full else None)
        relative = source.repository.application if self.full else 'profiles/application.yaml'
        raw = self.snapshot.read('application/settings', self.root / relative, max_bytes=1024*1024)
        self.settings = validate_settings(load_yaml(raw.decode()))
        self._geometry = None
        self._nav_sources = None

    def request(self, request):
        entry = request.get('entry')
        return dict(self.settings['requests'].get(entry, {}), **request)

    def profile(self, entry, fallback):
        return self.settings['profiles'].get(entry, fallback)

    def path(self, package, relative):
        target = package + '/' + relative
        source = self.layout['assets'].get(target) if self.layout else None
        return self.root / source if source is not None else None

    def generated(self, package, relative):
        if not self.full:
            return None
        if (package == 'sentry_description' and relative.startswith('urdf/')) or (
                package == 'sentry_simulation' and relative.startswith('models/')):
            if self._geometry is None:
                from .geometry import render_snapshot
                self._geometry = render_snapshot(self.snapshot, self.root, self.layout['assets'])
            return self._geometry.get(Path('src') / package / relative)
        return None

    def nav(self, filename):
        profile = next(key for key, value in nav2gen.OUTPUTS.items() if value == filename)
        if self._nav_sources is None:
            self._nav_sources = {}
            for fragment, sources in self.layout['nav2_fragments'].items():
                merged, provenance, origins = {}, {}, {}
                from .core import source_locations
                from .plan import sha256
                import yaml
                for relative in sources:
                    raw = self.snapshot.read('application/nav/' + relative, self.root / relative,
                                             max_bytes=1024*1024)
                    text = raw.decode(); document = load_yaml(text)
                    locations = source_locations(text)
                    for key, value in nav2gen.leaves(document):
                        if key in origins:
                            raise ValueError('Duplicate Nav2 maintenance owner: ' + key)
                        origins[key] = dict(file=str(self.root / relative), key=key,
                            origin='application_config', sha256=sha256(raw),
                            **locations.get(tuple(key.split('.')), {}))
                    nav2gen.merge(merged, document, provenance, relative)
                identifier = 'application/nav_fragment/' + fragment
                self.snapshot.derive(identifier, yaml.safe_dump(merged, sort_keys=False).encode(), origins)
                self._nav_sources[fragment] = identifier
        return nav2gen.compose(self.snapshot, profile, sources=self._nav_sources, identity='application_snapshot')


def default_configuration_path():
    from ament_index_python.packages import get_package_prefix
    # Isolated workspace install; no cwd heuristic and no missing-file fallback.
    return Path(get_package_prefix('sentry_config')).resolve().parent.parent / 'config/tuning.yaml'


def prepare_report(request, *, config_file=None, output=None):
    """One bounded installed preparation path for normal entry launchers."""
    import json
    import subprocess
    import sys
    from .data import require_installed_compiler
    from .plan import RunPlan
    require_installed_compiler(InputSnapshot())
    config = Path(config_file) if config_file is not None else default_configuration_path()
    config = config.expanduser().absolute()
    supervisor = preparation_settings(config)
    if 'startup_timeout_s' in request:
        supervisor['startup']['timeout_s'] = request['startup_timeout_s']
        validate_settings(supervisor)
    command = [sys.executable, '-m', 'sentry_bringup.plan_cli', 'plan', '--installed',
               '--entry', request['entry'], '--config', str(config)]
    allowed = {'world', 'robot_radius', 'device', 'tag_filter', 'self_filter', 'map', 'mount',
               'legacy_validation', 'startup_timeout_s'}
    if set(request) - allowed - {'entry'}:
        raise ValueError('Unsupported preparation request fields')
    for key, value in request.items():
        if key == 'entry' or value is None:
            continue
        if key == 'legacy_validation':
            if type(value) is not bool:
                raise ValueError('legacy_validation must be boolean')
            command.append('--legacy-validation' if value else '--no-legacy-validation')
        else:
            option = 'startup-timeout' if key == 'startup_timeout_s' else key.replace('_', '-')
            command += ['--' + option, str(value)]
    if output is not None:
        command += ['--output', str(output)]
    result = subprocess.run(command, capture_output=True, text=True,
                            timeout=supervisor['preparation']['timeout_s'])
    if result.returncode:
        raise RuntimeError('Installed configuration preparation failed: ' + result.stderr)
    report = json.loads(result.stdout)
    settings = frozen_settings(RunPlan(report['plan']))
    if settings != supervisor:
        raise ValueError('Application settings changed during preparation; no mixed budgets or fallback')
    report['application'] = settings
    return report


def preparation_settings(config_file=None, factory_root=None):
    """Bound the child compiler before it runs; child returns this same frozen data.

    This read is a supervisor bootstrap only, never node/readiness expectations.
    The caller must reject a child whose frozen settings differ from this read.
    """
    snapshot = InputSnapshot()
    factory_root = Path(factory_root) if factory_root else layout.config_root()
    source = TuningSource(snapshot, root=factory_root, config_file=config_file)
    result = Application(source, factory_root).settings
    snapshot.verify()
    return copy.deepcopy(result)
