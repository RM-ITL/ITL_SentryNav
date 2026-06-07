import importlib.util
from pathlib import Path

from launch.actions import GroupAction, IncludeLaunchDescription
from launch_ros.actions import Node


def _load_competition_module():
    launch_file = Path(__file__).parents[1] / "launch" / "competition.launch.py"
    spec = importlib.util.spec_from_file_location("competition_launch", launch_file)
    module = importlib.util.module_from_spec(spec)
    assert spec.loader is not None
    spec.loader.exec_module(module)
    return module


def _flatten_entities(entities):
    flattened = []
    for entity in entities:
        flattened.append(entity)
        if isinstance(entity, GroupAction):
            flattened.extend(_flatten_entities(entity.get_sub_entities()))
    return flattened


def _node_executables(entities):
    executables = []
    for entity in entities:
        if isinstance(entity, Node):
            executables.append(str(entity.node_executable))
    return executables


def _include_argument_dict(include_action):
    return {str(key): str(value) for key, value in include_action.launch_arguments}


def test_competition_uses_cmd_vel_adapter_not_legacy_frame_nodes():
    module = _load_competition_module()
    entities = _flatten_entities(module.generate_launch_description().entities)

    executables = _node_executables(entities)

    assert "frame_publisher_node" not in executables
    assert "twist_transformer_node" not in executables

    include_paths = [str(entity.launch_description_source.location) for entity in entities if isinstance(entity, IncludeLaunchDescription)]
    assert any("sentry_frame_adapter" in path and "cmd_vel_adapter.launch.py" in path for path in include_paths)


def test_competition_disables_sisyphus_internal_tf_owners():
    module = _load_competition_module()
    entities = _flatten_entities(module.generate_launch_description().entities)

    sisyphus_includes = [
        entity
        for entity in entities
        if isinstance(entity, IncludeLaunchDescription)
        and "sisyphus_nav" in str(entity.launch_description_source.location)
        and "sisyphus_bringup.launch.py" in str(entity.launch_description_source.location)
    ]

    assert len(sisyphus_includes) == 1
    launch_args = _include_argument_dict(sisyphus_includes[0])

    assert launch_args["start_localization"] == "false"
    assert launch_args["start_odom_bridge"] == "false"
    assert launch_args["start_robot_state_publisher"] == "false"
