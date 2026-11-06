"""Evaluate real include scopes, never execute Node/Timer actions or start the stack."""
import importlib.util
from pathlib import Path
import shutil

import pytest
import yaml
from launch import LaunchContext, LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, TimerAction
from launch.utilities import perform_substitutions
from launch_ros.actions import Node
from launch_ros.utilities import evaluate_parameters
import sentry_config.core as config_core

ROOT = Path(__file__).parents[3]


def load(relative):
    spec = importlib.util.spec_from_file_location("tuning_launch_" + Path(relative).stem, ROOT / relative)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def includes(action):
    if isinstance(action, IncludeLaunchDescription):
        yield action
    elif isinstance(action, GroupAction):
        for child in action.get_sub_entities():
            yield from includes(child)


def include_path(action):
    source = action.launch_description_source
    return perform_substitutions(LaunchContext(), source._LaunchDescriptionSource__location)


def evaluate_without_processes(action, context, nodes):
    if isinstance(action, Node):
        if action.condition is None or action.condition.evaluate(context):
            nodes[str(action.node_executable)] = evaluate_parameters(context, action._Node__parameters)[0]
        return
    if isinstance(action, LaunchDescription):
        children = action.entities
    else:
        assert not isinstance(action, TimerAction), "Do not schedule real timer/stack actions in a unit test"
        children = action.visit(context) or []
    for child in children:
        evaluate_without_processes(child, context, nodes)


@pytest.mark.parametrize("relative", [
    "src/sentry_bringup/launch/competition.launch.py",
    "src/sentry_simulation/launch/simulation_bringup.launch.py",
])
def test_distinct_adapter_and_gate_rates_survive_real_include_scopes(tmp_path, monkeypatch, relative):
    root = tmp_path / "config"
    shutil.copytree(ROOT / "config", root)
    for relative_file, role, rate in [('control/frame_adapter.yaml', 'adapter', 37.0),
                                      ('control/safety_gate.yaml', 'gate', 61.0)]:
        path = root / relative_file
        data = yaml.safe_load(path.read_text())
        data['execution'][role]['publish_rate_hz'] = rate
        path.write_text(yaml.safe_dump(data))
    monkeypatch.setattr(config_core, "installed_config_root", lambda: root)
    description = load(relative).generate_launch_description()
    context = LaunchContext()
    # These are the two existing top-level aliases, not new undeclared numeric knobs.
    context.launch_configurations.update(cmd_vel_timeout_s="0.17", command_timeout_s="0.17")
    for action in description.entities:
        if isinstance(action, DeclareLaunchArgument):
            action.execute(context)
    candidates = []
    for action in description.entities:
        candidates.extend(action.actions if isinstance(action, TimerAction) else [action])
    selected = [action for action in candidates if isinstance(action, GroupAction) and
                any(Path(include_path(inc)).name in ("cmd_vel_adapter.launch.py", "safety_gate.launch.py")
                    for inc in includes(action))]
    assert len(selected) == 2, "Both numeric consumers must be scoped to prevent default leakage"
    nodes = {}
    for action in selected:
        evaluate_without_processes(action, context, nodes)
        assert "publish_rate_hz" not in context.launch_configurations
    assert nodes["cmd_vel_adapter_node"]["publish_rate_hz"] == 37.0
    assert nodes["safety_gate_node"]["publish_rate_hz"] == 61.0
    assert nodes["cmd_vel_adapter_node"]["cmd_vel_timeout_s"] == .17
    assert nodes["safety_gate_node"]["cmd_vel_timeout_s"] == .17
