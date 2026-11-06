"""B1 execution fragment: installed inputs -> fixed plan -> registered ROS Nodes.

The enclosing first-trial entry is NOT executable from this fragment. The
explicit mock-only bench consumer exists for conformance and safe integration;
real serial navigation awaits the complete entry/resource/policy adapter.
"""
import importlib
from pathlib import Path
import sys

from sentry_config.data import TuningSource
from sentry_config.execution import execution_parameters
from sentry_config.plan import InputSnapshot, RunPlan, load_bundle, sha256, stable_read
from sentry_config.schema import BINDINGS

ENTRY = 'first_trial/navigation@2'
SCOPE = 'execution@2'
POLICY = 'first_trial/execution-static@2'
LEGACY_IDENTITY = ('first_trial/navigation@1', 'execution@1', 'first_trial/execution-static@1')
UNCOVERED = ['description', 'livox', 'sensor', 'point_lio', 'pose_adapter', 'map_to_odom',
             'map_server', 'map_manager', 'loam', 'terrain', 'terrain_ext', 'controller',
             'planner', 'behavior', 'bt', 'smoother', 'waypoint', 'navigation_manager',
             'entry_policy', 'resources', 'runtime_identity']
ROLES = {
    'adapter': ('sentry_frame_adapter', 'cmd_vel_adapter_node', '/cmd_vel_adapter'),
    'gate': ('sentry_frame_adapter', 'safety_gate_node', '/safety_gate'),
    'bridge': ('sentry_bridge', 'sentry_bridge_node', '/sentry_bridge'),
}
REMAPPINGS = {
    'adapter': [['cmd_vel', '/cmd_vel_gated']],
    'gate': [['cmd_vel_in', '/cmd_vel_gated'], ['cmd_vel_out', '/cmd_vel'],
             ['sensor_health', '/sensor/mid360/health'], ['localization_status', '/localization/status'],
             ['frame_status', '/sentry_frame_adapter/status'], ['bridge_status', '/sentry_bridge/status'],
             ['terrain_map', '/terrain_map'], ['terrain_map_ext', '/terrain_map_ext']],
    'bridge': [],
}


def _modules():
    return [importlib.import_module(name) for name in (
        'sentry_config', 'sentry_config.core', 'sentry_config.schema', 'sentry_config.execution',
        'sentry_config.ros_yaml', 'sentry_config.plan', 'sentry_config.data', 'sentry_config.layout',
        'sentry_bringup', 'sentry_bringup.execution_plan')]


def _installed_roots():
    from ament_index_python.packages import get_package_prefix
    prefixes = {name: Path(get_package_prefix(name)).resolve()
                for name in ('sentry_config', 'sentry_bringup', 'sentry_frame_adapter', 'sentry_bridge')}
    # This workspace uses an isolated colcon install. Mixed prior overlays are
    # not silently accepted as one installation.
    if len({path.parent for path in prefixes.values()}) != 1:
        raise ValueError('Execution plan packages come from different install bases')
    for module in _modules():
        package = module.__name__.split('.')[0]
        path = Path(module.__file__).absolute()
        if not (path.is_relative_to(prefixes[package]) or path.resolve().is_relative_to(prefixes[package])):
            raise ValueError('Installed plan loaded source/development module: ' + module.__name__)
    return prefixes


def compile_execution(*, config_root=None, overrides=None, bench=False, config_file=None):
    """No discovery, launch, serial or writes. Explicit root means preview only.

    bench=True retains startup hold and all required health/terrain gates; only
    the bridge's physical device access is disabled. It is never first-trial
    readiness, and real serial plans have no public execution consumer yet.
    """
    installed = config_root is None
    if installed and overrides:
        raise ValueError('Installed plan does not accept preview overrides')
    prefixes = _installed_roots() if installed else {}
    root = prefixes['sentry_config'] / 'share/sentry_config/config' if installed else Path(config_root)
    root = root.resolve()
    snapshot = InputSnapshot()
    # Share the complete-entry data capture: modular inputs are not mistaken
    # for legacy config/modules alongside the exclusive tuning entry identity.
    source = TuningSource(snapshot, root=root, config_file=config_file)
    config = source.resolve('first_trial', overrides)
    for module in _modules():
        snapshot.read('module/' + module.__name__, module.__file__)
    snapshot.read('python', Path(sys.executable).resolve())
    if installed:
        snapshot.read('launch/execution_plan_bench', prefixes['sentry_bringup'] /
                      'share/sentry_bringup/launch/execution_plan_bench.launch.py')
        for package, executable, _ in ROLES.values():
            snapshot.read('executable/' + package + '/' + executable,
                          prefixes[package] / 'lib' / package / executable)
    structural = {
        'adapter': {},
        'gate': dict(startup_inhibit=True, require_bridge_status=True, require_terrain=True),
        'bridge': dict(use_serial=not bench, mock_serial=bench),
    }
    processes = {}
    for role, (package, executable, node) in ROLES.items():
        values = execution_parameters(role, config, structural[role])
        trace = {name: config.explain(key) for name, key in BINDINGS[role].items()}
        trace.update({name: {'source': 'first_trial execution binding', 'value': value}
                      for name, value in values.items() if name not in trace})
        processes[role] = dict(package=package, executable=executable,
                               nodes={node: values}, remappings=REMAPPINGS[role],
                               arguments=[], provenance={node: trace})
    snapshot.verify()
    return RunPlan(dict(schema_version=1, entry=ENTRY, scope=SCOPE, policy=POLICY,
                        mode='installed' if installed else 'source_preview', processes=processes,
                        inputs=snapshot.report(), unresolved=list(UNCOVERED)))


def policy_report(plan):
    """Independent static subset, never readiness. Full entry policy is unresolved."""
    data = plan.document
    gate = data['processes']['gate']['nodes']['/safety_gate']
    rules = dict(enabled=True, startup_inhibit=True, require_sensor_health=True,
                 require_localization_status=True, require_frame_status=True,
                 require_bridge_status=True, require_terrain=True)
    if data['scope'] == 'execution@1':
        # Frozen historical interpretation only; no new compiler emits this scope.
        rules.update(terrain_timeout_s=.3, max_planar_speed_mps=.35, max_angular_speed_radps=0.)
    rows = [dict(node='/safety_gate', parameter=key, actual=gate.get(key), expected=value,
                 supported=type(gate.get(key)) is type(value) and gate.get(key) == value)
            for key, value in rules.items()]
    return dict(policy=data['policy'], checks=rows,
                status='supported_in_scope' if all(r['supported'] for r in rows) else 'policy_not_supported',
                runtime_health='not_observed', whole_entry_ready=False)


def validate_execution(plan, *, installed=False, bench=False):
    data = plan.document
    identity = (data['entry'], data['scope'], data['policy'])
    if identity not in ((ENTRY, SCOPE, POLICY), LEGACY_IDENTITY) or set(data['processes']) != set(ROLES):
        raise ValueError('Unsupported execution plan entry/scope/roles')
    if data['unresolved'] != UNCOVERED:
        raise ValueError('Execution fragment cannot claim full entry coverage')
    for role, (package, executable, node) in ROLES.items():
        process = data['processes'][role]
        if (process['package'], process['executable']) != (package, executable) or set(process['nodes']) != {node}:
            raise ValueError('Process identity mismatch: ' + role)
        if process['arguments'] or process['remappings'] != REMAPPINGS[role]:
            raise ValueError('Unregistered arguments/remappings: ' + role)
        # Use only the schema and shared structural contract here, not current
        # numeric config defaults. Consumption must not re-resolve configuration.
        if identity == LEGACY_IDENTITY:
            from sentry_config.legacy_execution import STRUCTURAL_DEFAULTS
            from sentry_config.legacy_schema import BINDINGS as bindings, validate_value
        else:
            from sentry_config.execution import STRUCTURAL_DEFAULTS
            from sentry_config.schema import BINDINGS as bindings, validate_value
        values = process['nodes'][node]
        if set(values) != set(STRUCTURAL_DEFAULTS[role]) | set(bindings[role]):
            raise ValueError('Execution parameter coverage mismatch: ' + role)
        for name, key in bindings[role].items():
            validate_value(key, values[name])
        for name, default in STRUCTURAL_DEFAULTS[role].items():
            if type(values[name]) is not type(default):
                raise ValueError('Structural type mismatch: ' + name)
        provenance = process['provenance']
        if set(provenance) != {node} or set(provenance[node]) != set(values):
            raise ValueError('Provenance coverage mismatch: ' + role)
        for name, value in values.items():
            row = provenance[node][name]
            if not isinstance(row, dict) or type(row.get('value')) is not type(value) or row['value'] != value:
                raise ValueError('Provenance final value mismatch: ' + name)
    adapter = data['processes']['adapter']['nodes']['/cmd_vel_adapter']
    gate = data['processes']['gate']['nodes']['/safety_gate']
    if (adapter['source_frame'], adapter['target_frame'], gate['terrain_frame']) != ('fake_yaw_base', 'big_yaw_link', 'odom'):
        raise ValueError('Unregistered execution frames')
    if adapter['use_sim_time'] is not False or gate['use_sim_time'] is not False:
        raise ValueError('Execution fragment only supports the first-trial wall clock')
    if installed:
        if data['mode'] != 'installed':
            raise ValueError('Source preview cannot be executed')
        prefixes = _installed_roots()
        expected = {'module/' + module.__name__: Path(module.__file__).resolve() for module in _modules()}
        expected['python'] = Path(sys.executable).resolve()
        expected['launch/execution_plan_bench'] = prefixes['sentry_bringup'] / 'share/sentry_bringup/launch/execution_plan_bench.launch.py'
        for package, executable, _ in ROLES.values():
            expected['executable/' + package + '/' + executable] = prefixes[package] / 'lib' / package / executable
        for identifier, path in expected.items():
            row = data['inputs'].get(identifier)
            if row is None or Path(row['resolved_path']) != path.resolve() or sha256(stable_read(path)) != row['sha256']:
                raise ValueError('Installed implementation identity changed: ' + identifier)
    if bench:
        bridge = data['processes']['bridge']['nodes']['/sentry_bridge']
        if bridge['use_serial'] is not False or bridge['mock_serial'] is not True:
            raise ValueError('Bench consumer only accepts an explicit mock plan')
        if bridge['decision_default_permit'] is not False:
            raise ValueError('Bench default decision permit must be false')
        if policy_report(plan)['status'] != 'supported_in_scope':
            raise ValueError('policy_not_supported for held execution bench')
    return plan


def emit_bench(bundle):
    """Construct actual Nodes from fixed files, after validating the entire fragment."""
    plan = validate_execution(load_bundle(bundle), installed=True, bench=True)
    from launch.actions import RegisterEventHandler, EmitEvent
    from launch.event_handlers import OnProcessExit
    from launch.events import Shutdown
    from launch_ros.actions import Node
    actions = []
    for role, (package, executable, node) in ROLES.items():
        process = plan.document['processes'][role]
        action = Node(package=package, executable=executable, name=node.lstrip('/'), output='screen',
                      parameters=[str(Path(bundle).absolute() / 'parameters' / (role + '.yaml'))],
                      remappings=[tuple(pair) for pair in process['remappings']])
        # Any required child exiting shuts down the owned launch, including a
        # zero exit code. Does not kill unrelated processes on the machine.
        actions.extend([RegisterEventHandler(OnProcessExit(target_action=action,
                        on_exit=[EmitEvent(event=Shutdown(reason=role + ' exited'))])), action])
    return actions
