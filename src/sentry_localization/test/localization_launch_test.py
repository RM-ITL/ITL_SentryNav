import importlib.util
from pathlib import Path

from launch import LaunchContext
from launch.utilities import perform_substitutions
from launch_ros.actions import Node


def _load_localization_module():
    launch_file = Path(__file__).parents[1] / "launch" / "localization.launch.py"
    spec = importlib.util.spec_from_file_location("sentry_localization_launch", launch_file)
    module = importlib.util.module_from_spec(spec)
    assert spec.loader is not None
    spec.loader.exec_module(module)
    return module


def _as_string(value, context):
    if isinstance(value, tuple):
        return perform_substitutions(context, list(value))
    return str(value)


def _node_parameter(node, context, wanted_name):
    for param_map in getattr(node, "_Node__parameters"):
        for key, value in param_map.items():
            if _as_string(key, context) == wanted_name:
                return _as_string(value, context)
    raise AssertionError(f"missing node parameter: {wanted_name}")


def _canonical_parameter_value(value):
    return value.splitlines()[0].strip()


def test_pose_adapter_publishes_nav2_odom_topic():
    module = _load_localization_module()
    entities = module.generate_launch_description().entities
    context = LaunchContext()

    pose_adapter_nodes = [
        entity
        for entity in entities
        if isinstance(entity, Node) and str(entity.node_executable) == "pose_adapter_node"
    ]

    assert len(pose_adapter_nodes) == 1
    assert _canonical_parameter_value(
        _node_parameter(pose_adapter_nodes[0], context, "output_odom_topic")
    ) == "/odom"


def test_pose_adapter_node_default_matches_nav2_odom_contract():
    package_dir = Path(__file__).parents[1]
    node_source = package_dir / "src" / "pose_adapter_node.cpp"
    node_header = package_dir / "include" / "sentry_localization" / "pose_adapter_node.hpp"

    assert 'declare_parameter<std::string>("output_odom_topic", "/odom")' in node_source.read_text(encoding="utf-8")
    assert "/localization/odom" not in node_header.read_text(encoding="utf-8")
