"""YAML application and historical isolation, without ROS graph/device startup.

These are source-preview and pure-consumer tests, not installed cold-start or
vehicle acceptance. The workspace fixture never writes generated source assets.
"""
import copy
import importlib.util
import os
from pathlib import Path
import shutil
import subprocess
import sys
from xml.etree import ElementTree as ET

import pytest
import yaml

ROOT = Path(__file__).parents[3]
sys.path[:0] = [str(ROOT / "src/sentry_config"), str(ROOT / "src/sentry_bringup")]
from sentry_bringup.entry import compile_entry, entry_policy, validate_entry
from sentry_bringup.execution_plan import validate_execution
from sentry_config.application import frozen_settings
from sentry_config.compare import compare, yaml_snapshot
from sentry_config.plan import load_bundle, materialize

FIXTURES = Path(__file__).parent / "fixtures"
ENTRIES = ("first_trial/navigation", "first_trial/mapping", "standalone_frame",
           "simulation", "production_sim")


def test_importing_normal_launcher_does_not_preload_source_config_modules(tmp_path):
    # Launchers may import stdlib-only helpers before preparation, but must not
    # load the source CLI map wrapper that prepends src/sentry_config to sys.path.
    program = (
        "import sys; sys.path.insert(0, sys.argv[1]); import new_sentry_trial; "
        "assert 'sentry_config' not in sys.modules; "
        "assert sys.argv[2] not in sys.path"
    )
    result = subprocess.run(
        [sys.executable, "-B", "-c", program, str(ROOT / "scripts"), str(ROOT / "src/sentry_config")],
        cwd=tmp_path, env={**os.environ, "PYTHONPATH": ""}, capture_output=True, text=True, timeout=10)
    assert result.returncode == 0, result.stderr


@pytest.fixture
def workspace(tmp_path):
    root = tmp_path / "workspace"
    shutil.copytree(ROOT / "config", root / "config")
    # Source-preview implementation/resources only; the independently copied
    # configuration is the only mutable part of this fixture.
    (root / "src").symlink_to(ROOT / "src", target_is_directory=True)
    return root


def change(path, update):
    document = yaml.safe_load(path.read_text())
    update(document)
    path.write_text(yaml.safe_dump(document, sort_keys=False))


def request(entry, root):
    result = dict(entry=entry, robot_radius=.42)
    if entry.startswith("first_trial/"):
        result["world"] = "lab_map"  # no obsolete trial_ name gate
    if entry == "first_trial/navigation":
        (root / "lab_map.pgm").write_bytes(b"P5\n10 10\n255\n" + bytes([254]) * 100)
        path = root / "lab_map.yaml"
        path.write_text("image: lab_map.pgm\nresolution: 0.1\norigin: [0.0, 0.0, 0.0]\n"
                        "negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n")
        result["map"] = str(path)
    return result


@pytest.mark.parametrize("entry", ENTRIES)
def test_selected_profile_is_the_single_numeric_source_for_every_entry(workspace, entry):
    profile = {"extends": "first_trial" if entry.startswith("first_trial/") or
               entry == "production_sim" else "competition", "values": {
        "execution": {"command_timeout_s": .17, "gate": {
            "max_planar_speed_mps": .6, "max_angular_speed_radps": .8}},
    }}
    (workspace / "config/profiles/experiment.yaml").write_text(yaml.safe_dump(profile))
    change(workspace / "config/tuning.yaml", lambda d: d["profiles"].update(
        experiment="profiles/experiment.yaml"))
    change(workspace / "config/profiles/application.yaml", lambda d: d["profiles"].update(
        {entry: "experiment"}))
    plan = compile_entry(request(entry, workspace), workspace=workspace)
    assert plan.document["scope"] == "entry@4"
    validate_entry(plan, inspect=True)
    assert entry_policy(plan)["status"] == "supported"
    if entry == "first_trial/mapping":
        assert not {"adapter", "gate", "bridge", "controller"} & plan.document["processes"].keys()
        return
    processes = plan.document["processes"]
    for role in {"adapter", "gate", "bridge"} & processes.keys():
        process = processes[role]
        node = next(iter(process["nodes"]))
        assert process["nodes"][node]["cmd_vel_timeout_s"] == .17
        trace = process["provenance"][node]["cmd_vel_timeout_s"]
        assert trace["history"][-1]["layer"] == "experiment"
    assert processes["gate"]["nodes"]["/safety_gate"]["max_planar_speed_mps"] == .6
    assert processes["gate"]["nodes"]["/safety_gate"]["max_angular_speed_radps"] == .8
    if "sim_executor" in processes:
        assert processes["sim_executor"]["nodes"]["/sim_chassis_executor"]["input_timeout_s"] == .17


@pytest.mark.parametrize("limit", [.30, .60, 1.20])
def test_first_trial_limits_follow_its_yaml_without_an_extra_ceiling(workspace, limit):
    def tune(document):
        document["values"]["execution"]["gate"].update(
            max_planar_speed_mps=limit, max_angular_speed_radps=.9)
        document["values"]["navigation"]["validation"].update(
            controller_axis_speed_mps=limit + .2, angular_speed_radps=.7)

    change(workspace / "config/profiles/first_trial.yaml", tune)
    plan = compile_entry(request("first_trial/navigation", workspace), workspace=workspace)
    validate_entry(plan)
    assert entry_policy(plan)["status"] == "supported"
    processes = plan.document["processes"]
    assert processes["gate"]["nodes"]["/safety_gate"]["max_planar_speed_mps"] == limit
    controller = processes["controller"]["nodes"]["/controller_server"]
    assert controller["FollowPath.vx_max"] == limit + .2
    assert controller["FollowPath.vx_min"] == -(limit + .2)
    assert controller["FollowPath.wz_max"] == .7
    # Parameter adoption does not change the adapter's independent /cmd_spin wiring.
    assert processes["adapter"]["remappings"] == [["cmd_vel", "/cmd_vel_gated"]]


def test_next_snapshot_adopts_data_without_mutating_the_previous_bundle(workspace, tmp_path):
    req = request("first_trial/mapping", workspace)
    first = compile_entry(req, workspace=workspace)
    destination = materialize(first, tmp_path / "first_bundle")
    bytes_before = {p.relative_to(destination): p.read_bytes() for p in destination.rglob("*") if p.is_file()}
    change(workspace / "config/localization/point_lio_mid360.yaml",
           lambda d: d["/**"]["ros__parameters"]["mapping"].update(initialize_gyro_bias=True))
    change(workspace / "config/sensors/pipeline.yaml",
           lambda d: d["/**"]["ros__parameters"].update(max_future_s=0.0))
    change(workspace / "config/profiles/application.yaml",
           lambda d: d["readiness"].update(tf_max_age_s=.8))
    second = compile_entry(req, workspace=workspace)
    assert second.document["processes"]["point_lio"]["nodes"]["/point_lio"]["mapping.initialize_gyro_bias"] is True
    assert second.document["processes"]["sensor"]["nodes"]["/mid360_pipeline_node"]["max_future_s"] == 0.0
    assert frozen_settings(second)["readiness"]["tf_max_age_s"] == .8
    loaded = load_bundle(destination)
    assert loaded.semantic_sha256 == first.semantic_sha256 != second.semantic_sha256
    assert frozen_settings(loaded)["readiness"]["tf_max_age_s"] == .3
    assert bytes_before == {p.relative_to(destination): p.read_bytes() for p in destination.rglob("*") if p.is_file()}


def test_supported_native_parameter_absent_from_factory_reaches_the_plan(workspace):
    path = workspace / "config/control/controller.yaml"
    document = yaml.safe_load(path.read_text())
    values = document["controller_server"]["ros__parameters"]["FollowPath"]
    assert "retry_attempt_limit" not in values
    values["retry_attempt_limit"] = 3
    path.write_text(yaml.safe_dump(document, sort_keys=False))
    plan = compile_entry(request("first_trial/navigation", workspace), workspace=workspace)
    assert plan.document["processes"]["controller"]["nodes"]["/controller_server"]["FollowPath.retry_attempt_limit"] == 3
    validate_entry(plan)


@pytest.mark.parametrize('entry', ['first_trial/navigation', 'simulation', 'production_sim'])
@pytest.mark.parametrize('setting,value', [('model_dt', .01), ('temperature', 1e100)])
def test_invalid_native_algorithm_inputs_fail_during_normal_preparation(workspace, entry, setting, value):
    change(workspace / 'config/control/controller.yaml',
           lambda d: d['controller_server']['ros__parameters']['FollowPath'].update({setting: value}))
    with pytest.raises(ValueError, match='model_dt|float32'):
        compile_entry(request(entry, workspace), workspace=workspace)


def test_entry_derived_speed_is_checked_in_its_actual_float_storage(workspace):
    change(workspace / 'config/profiles/first_trial.yaml', lambda d:
           d['values']['navigation']['validation'].update(controller_axis_speed_mps=1e100))
    with pytest.raises(ValueError, match='float32'):
        compile_entry(request('first_trial/navigation', workspace), workspace=workspace)


def test_projection_relationships_are_checked_on_final_mapping_values(workspace):
    change(workspace / 'config/localization/mapping/projection.yaml', lambda d:
           d['mapping_pointcloud_to_laserscan']['ros__parameters'].update(range_min=9.0, range_max=1.0))
    with pytest.raises(ValueError, match='range_min'):
        compile_entry(request('first_trial/mapping', workspace), workspace=workspace)


def test_frozen_nominal_body_is_used_by_both_radius_check_and_gazebo_consumer(workspace, tmp_path):
    change(workspace / "config/robot/simulation/body_profiles.yaml",
           lambda d: d["nominal_520"].update(x=.3, y=.3))
    plan = compile_entry(dict(entry="production_sim", robot_radius=.25), workspace=workspace)
    validate_entry(plan, inspect=True)
    bundle = materialize(plan, tmp_path / "geometry_bundle")
    # Changing today's file cannot change either validation or the model consumer.
    change(workspace / "config/robot/simulation/body_profiles.yaml",
           lambda d: d["nominal_520"].update(x=2.0, y=2.0))
    validate_entry(load_bundle(bundle), inspect=True)
    spec = importlib.util.spec_from_file_location("application_gazebo", ROOT / "src/sentry_simulation/launch/gazebo.launch.py")
    gazebo = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(gazebo)
    model = gazebo._body_profile_model_xml((bundle / "resources/simulation_model").read_text(),
                                           "nominal_520", bundle / "resources/simulation_body")
    chassis = ET.fromstring(model).find("model/link[@name='chassis']")
    sizes = chassis.findall("collision/geometry/box/size")
    assert sizes and all([float(v) for v in size.text.split()][:2] == [.3, .3] for size in sizes)
    # Only the nominal chassis box is covered, not a measured full swept envelope.


@pytest.mark.parametrize("contract", ["schema", "bindings", "structural"])
def test_historical_execution_contracts_are_isolated_from_current_schema(monkeypatch, contract):
    import sentry_config.schema as schema
    import sentry_config.execution as execution

    current = compile_entry(dict(entry="standalone_frame"), workspace=ROOT)
    old_entry = load_bundle(FIXTURES / "entry_v3_standalone", allow_relocated=True)
    old_execution = load_bundle(FIXTURES / "execution_v1_bench", allow_relocated=True)
    before = old_entry.document
    if contract == "schema":
        def changed(*args):
            raise ValueError("changed live schema")
        monkeypatch.setattr(schema, "validate_value", changed)
    elif contract == "bindings":
        changed = copy.deepcopy(schema.BINDINGS)
        changed["adapter"]["invented"] = "execution.command_timeout_s"
        monkeypatch.setattr(schema, "BINDINGS", changed)
    else:
        changed = copy.deepcopy(execution.STRUCTURAL_DEFAULTS)
        changed["adapter"]["invented"] = True
        monkeypatch.setattr(execution, "STRUCTURAL_DEFAULTS", changed)
    with pytest.raises(ValueError, match="changed live schema|coverage mismatch"):
        validate_entry(current, inspect=True)
    validate_entry(old_entry, inspect=True)
    validate_execution(old_execution, bench=True)
    files = [(str(p), p.read_text()) for p in sorted((FIXTURES / "entry_v3_standalone/parameters").glob("*.yaml"))]
    assert compare(old_entry, yaml_snapshot(files), evidence_level="values_only")["status"] == "MATCH_IN_SCOPE"
    assert old_entry.document == before


def test_historical_v3_layout_does_not_follow_current_validator(monkeypatch):
    import sentry_config.layout as layout

    current = compile_entry(dict(entry="first_trial/mapping", world="lab_map", robot_radius=.42), workspace=ROOT)
    def changed(*args):
        raise ValueError("changed live layout")
    monkeypatch.setattr(layout, "validate_runtime_parameters", changed)
    with pytest.raises(ValueError, match="changed live layout"):
        validate_entry(current, inspect=True)
    for version in (1, 2, 3):
        validate_entry(load_bundle(FIXTURES / f"entry_v{version}_mapping", allow_relocated=True), inspect=True)


def readiness_cli():
    spec = importlib.util.spec_from_file_location(
        'application_readiness_cli', ROOT / 'src/sentry_bringup/scripts/check_runtime_readiness.py')
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


@pytest.mark.parametrize('entry,mode,ordinary_sim,clock', [
    ('first_trial/mapping', 'mapping', False, False),
    ('first_trial/navigation', 'navigation', False, False),
    ('simulation', 'navigation', True, True),
    ('production_sim', 'navigation', False, True),
])
def test_readiness_cli_derives_topology_clock_and_budgets_from_bundle(
        workspace, tmp_path, monkeypatch, entry, mode, ordinary_sim, clock):
    plan = compile_entry(request(entry, workspace), workspace=workspace)
    bundle = materialize(plan, tmp_path / 'readiness_bundle')
    # A later edit cannot alter this check's settings or expected parameters.
    change(workspace / 'config/profiles/application.yaml',
           lambda d: d['readiness'].update(sample_window_s=99.0))
    cli = readiness_cli()
    observed = []
    monkeypatch.setattr(cli, 'collect', lambda *a, **k: observed.append((a, k)) or {})
    monkeypatch.setattr(sys, 'argv', ['check_runtime_readiness', '--bundle', str(bundle)])
    assert cli.main() == 1  # no ROS samples; never a fabricated healthy PASS
    args, kwargs = observed.pop()
    assert args[:3] == (mode, ordinary_sim, 8.0)
    assert kwargs['use_sim_time'] is clock
    assert kwargs['settings'] == frozen_settings(plan)['readiness']


@pytest.mark.parametrize('options', [
    ['--duration', '9'], ['--mode', 'navigation'], ['--simulation'],
    ['--lidar-mount', 'legacy'], ['--required-radius', '.41'],
])
def test_readiness_cannot_mix_live_cli_expectations_with_bundle(
        workspace, tmp_path, monkeypatch, options):
    plan = compile_entry(request('first_trial/mapping', workspace), workspace=workspace)
    bundle = materialize(plan, tmp_path / 'readiness_bundle')
    cli = readiness_cli()
    def forbidden(*args, **kwargs):
        raise AssertionError('Mismatched request reached ROS collection')
    monkeypatch.setattr(cli, 'collect', forbidden)
    monkeypatch.setattr(sys, 'argv', ['check_runtime_readiness', '--bundle', str(bundle), *options])
    with pytest.raises(SystemExit) as error:
        cli.main()
    assert error.value.code == 2


@pytest.mark.parametrize('entry', ['simulation', 'production_sim'])
def test_planned_simulation_timers_consume_frozen_yaml(workspace, tmp_path, monkeypatch, entry):
    import launch.actions
    import launch_ros.actions
    from sentry_bringup import entry_runtime
    from sentry_bringup.entry import ROLES

    selected = dict(description=1.1, sensor=2.2, localization=3.3, execution=4.4, navigation=5.5)
    change(workspace / 'config/profiles/simulation_runtime.yaml',
           lambda d: d.update(launch_delays=selected))
    plan = compile_entry(request(entry, workspace), workspace=workspace)
    bundle = materialize(plan, tmp_path / 'timed_bundle')
    change(workspace / 'config/profiles/simulation_runtime.yaml',
           lambda d: d.update(launch_delays={key: 99.0 for key in selected}))
    # Construct real launch actions only; a source preview is never executed.
    monkeypatch.setattr(entry_runtime, 'validate_entry',
                        lambda p, **_: validate_entry(p, inspect=True))
    nodes, periods = {}, {}
    real_node, real_timer = launch_ros.actions.Node, launch.actions.TimerAction
    def node(**kwargs):
        action = real_node(**kwargs)
        nodes[id(action)] = kwargs['name']
        return action
    def timer(**kwargs):
        periods[nodes[id(kwargs['actions'][-1])]] = kwargs['period']
        return real_timer(**kwargs)
    monkeypatch.setattr(launch_ros.actions, 'Node', node)
    monkeypatch.setattr(launch.actions, 'TimerAction', timer)
    stage = 'initial' if entry == 'production_sim' else None
    entry_runtime.emit_entry(bundle, tmp_path / 'attempt', stage)
    expected = {}
    for role, process in plan.document['processes'].items():
        if stage and plan.document['stages'][role] != stage:
            continue
        group = ('description' if role == 'description' else 'sensor' if role == 'sensor'
                 else 'localization' if role in ('point_lio', 'pose_adapter', 'map_to_odom')
                 else 'execution' if role in ('adapter', 'gate', 'sim_executor') else 'navigation')
        # Planner/controller also own costmap nodes; dict order does not name
        # the process's primary launch node.
        expected[ROLES[role][2].lstrip('/')] = selected[group]
    assert periods == expected


@pytest.mark.parametrize('drift', [False, True])
def test_production_map_uses_bound_world_and_refuses_reference_drift(workspace, tmp_path, drift):
    import json
    import runpy
    from types import SimpleNamespace
    from nav_msgs.msg import Odometry

    # A disposable source preview with an additional simple, static-box world.
    # Never add files through the shared src symlink or touch the real world.
    (workspace / 'src').unlink()
    (workspace / 'src').mkdir()
    for package in (ROOT / 'src').iterdir():
        target = workspace / 'src' / package.name
        if package.name == 'sentry_simulation':
            shutil.copytree(package, target, ignore=shutil.ignore_patterns('__pycache__'))
        else:
            target.symlink_to(package, target_is_directory=package.is_dir())
    world = workspace / 'src/sentry_simulation/worlds/application_selected.sdf'
    world.write_text('<sdf version="1.7"><world name="selected"><model name="selected_box">'
                     '<static>true</static><pose>2 1 0.5 0 0 0</pose><link name="body">'
                     '<collision name="box"><geometry><box><size>1 2 1</size></box></geometry>'
                     '</collision></link></model></world></sdf>')
    plan = compile_entry(dict(entry='production_sim', robot_radius=.42,
                              world='application_selected'), workspace=workspace)
    bundle = materialize(plan, tmp_path / 'world_bundle')
    if drift:
        world.write_text(world.read_text() + '\n<!-- changed after freeze -->\n')
    output = tmp_path / 'map_result'
    output.mkdir()
    # Exercise on_odom itself with a completed synthetic baseline. No Node,
    # fixture constructor, PTY, subprocess or Gazebo is started by this test.
    module = runpy.run_path(str(ROOT / 'src/sentry_simulation/sentry_simulation/sim_production_fixture.py'))
    fixture_type = module['Fixture']
    observation = Odometry()
    observation.header.stamp.sec = 1
    observation.pose.pose.orientation.w = 1.0
    children = {}
    fixture = SimpleNamespace(gt=observation, odom=None, children=children,
        baseline=[(0.0, 0.0, 0.0)] * 14, output=output, plan=plan,
        entry_bundle=str(bundle), bound_bundle=str(bundle), radius=.42,
        start=lambda role, command: children.update({role: command}),
        get_logger=lambda: SimpleNamespace(info=lambda _: None))
    fixture.map_world = lambda: fixture_type.map_world(fixture)
    if drift:
        with pytest.raises(ValueError, match='Referenced resource changed: simulation_world'):
            fixture_type.on_odom(fixture, observation)
        assert not (output / 'fixture.yaml').exists() and not children
    else:
        fixture_type.on_odom(fixture, observation)
        identity = json.loads((output / 'map_identity.json').read_text())
        assert identity['world'] == str(world.resolve())
        assert identity['boxes'] == [['selected_box/body', 2.0, 1.0, .5, 1.0]]
        assert 'navigation' in children
        bound = load_bundle(output / 'map_bound')
        assert bound.document['resources']['simulation_world'] == plan.document['resources']['simulation_world']

