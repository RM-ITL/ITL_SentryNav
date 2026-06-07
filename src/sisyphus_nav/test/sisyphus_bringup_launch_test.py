import importlib.util
import re
import xml.etree.ElementTree as ET
from pathlib import Path

from launch.actions import DeclareLaunchArgument
from launch_ros.actions import Node


def _load_sisyphus_bringup_module():
    launch_file = Path(__file__).parents[1] / "launch" / "sisyphus_bringup.launch.py"
    spec = importlib.util.spec_from_file_location("sisyphus_bringup_launch", launch_file)
    module = importlib.util.module_from_spec(spec)
    assert spec.loader is not None
    spec.loader.exec_module(module)
    return module


def _load_navigation_module():
    launch_file = Path(__file__).parents[1] / "launch" / "navigation.launch.py"
    spec = importlib.util.spec_from_file_location("sisyphus_navigation_launch", launch_file)
    module = importlib.util.module_from_spec(spec)
    assert spec.loader is not None
    spec.loader.exec_module(module)
    return module


def _declare_launch_argument_names(launch_description):
    names = set()
    for entity in launch_description.entities:
        if isinstance(entity, DeclareLaunchArgument):
            names.add(getattr(entity, "name", getattr(entity, "_name", None)))
    return names


def test_declares_v1_owner_disable_switches():
    module = _load_sisyphus_bringup_module()

    names = _declare_launch_argument_names(module.generate_launch_description())

    assert "start_localization" in names
    assert "start_odom_bridge" in names
    assert "start_robot_state_publisher" in names


def test_flag_parser_treats_false_variants_as_disabled():
    module = _load_sisyphus_bringup_module()

    assert module._is_enabled("false") is False
    assert module._is_enabled("0") is False
    assert module._is_enabled("no") is False
    assert module._is_enabled("true") is True
    assert module._is_enabled("1") is True


def test_navigation_does_not_launch_dead_velocity_smoother():
    module = _load_navigation_module()
    entities = module.generate_launch_description().entities

    executables = [
        str(entity.node_executable)
        for entity in entities
        if isinstance(entity, Node)
    ]

    assert "velocity_smoother" not in module.LIFECYCLE_NODES
    assert "velocity_smoother" not in executables


def test_recovery_tree_removes_spin_but_keeps_translation_recovery():
    tree_file = Path(__file__).parents[1] / "behavior_trees" / "navigate_w_recovery.xml"
    root = ET.parse(tree_file).getroot()
    tags = {element.tag for element in root.iter()}

    assert "Spin" not in tags
    assert "BackUp" in tags
    assert "Wait" in tags


def test_behavior_plugins_do_not_advertise_unused_spin_plugin():
    params_file = Path(__file__).parents[1] / "config" / "nav2_params.yaml"
    text = params_file.read_text(encoding="utf-8")

    plugins_line = re.search(r"behavior_plugins:\s*\[(.*?)\]", text)
    assert plugins_line is not None
    plugins = {item.strip() for item in plugins_line.group(1).split(",")}

    assert "spin" not in plugins
    assert {"backup", "drive_on_heading", "wait"}.issubset(plugins)
    assert "nav2_behaviors/Spin" not in text


def test_through_poses_bt_is_explicitly_marked_s2_5_placeholder():
    params_file = Path(__file__).parents[1] / "config" / "nav2_params.yaml"
    text = params_file.read_text(encoding="utf-8")

    assert "default_nav_through_poses_bt_xml" in text
    assert "S2.5" in text
    assert "through_poses" in text
    assert "S3" in text
