"""Static contract checks for the opt-in Odin overlay."""

import importlib.util
from pathlib import Path

import yaml
from launch import LaunchContext
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    OpaqueFunction,
)
from launch.utilities import perform_substitutions


PKG = Path(__file__).parents[1]


def _load(name: str):
    path = PKG / "launch" / name
    spec = importlib.util.spec_from_file_location(name.replace(".", "_"), path)
    module = importlib.util.module_from_spec(spec)
    assert spec.loader is not None
    spec.loader.exec_module(module)
    return module


def _declared(description):
    return {
        getattr(entity, "name", getattr(entity, "_name", None)): entity
        for entity in description.entities
        if isinstance(entity, DeclareLaunchArgument)
    }


def _default_value(entity):
    value = entity.default_value
    if isinstance(value, list):
        return perform_substitutions(LaunchContext(), value)
    return str(value)


def test_overlay_launch_declares_strict_driver_and_observation_controls():
    description = _load("odin1_overlay.launch.py").generate_launch_description()
    arguments = _declared(description)

    assert set(
        (
            "driver_mode",
            "config_file",
            "map_file",
            "map_dir",
            "launch_rviz",
            "start_driver",
            "require_driver",
            "start_adapter",
            "start_tf_monitor",
            "require_relocalization_tf",
            "adapter_config_file",
            "tf_config_file",
            "use_sim_time",
        )
    ).issubset(arguments)
    assert _default_value(arguments["driver_mode"]) == "odom"
    assert _default_value(arguments["launch_rviz"]) == "false"
    assert _default_value(arguments["require_driver"]) == "true"
    assert _default_value(arguments["require_relocalization_tf"]) == "auto"
    assert any(isinstance(entity, OpaqueFunction) for entity in description.entities)


def test_dual_entry_keeps_odin_optional():
    description = _load("odin1_dual.launch.py").generate_launch_description()
    arguments = _declared(description)
    assert _default_value(arguments["start_odin_driver"]) == "true"
    assert _default_value(arguments["start_odin_adapter"]) == "true"
    assert _default_value(arguments["require_odin_relocalization_tf"]) == "false"

    includes = [
        entity
        for entity in description.entities
        if isinstance(entity, IncludeLaunchDescription)
    ]
    assert len(includes) == 2
    source = (PKG / "launch" / "odin1_dual.launch.py").read_text(encoding="utf-8")
    assert "sentry_bringup" in source
    assert '"require_driver": "false"' in source


def test_relocalization_wrapper_requires_raw_direction_observation_only():
    source = (PKG / "launch" / "odin1_relocalization.launch.py").read_text(
        encoding="utf-8"
    )
    assert '"driver_mode": "relocalization"' in source
    assert '"require_relocalization_tf": "true"' in source
    assert "TransformBroadcaster" not in source
    assert "inver" not in source.lower()


def test_adapter_namespace_and_frame_contract_are_explicit():
    source = (PKG / "scripts" / "odin1_sensor_adapter.py").read_text(encoding="utf-8")
    config = yaml.safe_load(
        (PKG / "config" / "odin1_adapter.yaml").read_text(encoding="utf-8")
    )["odin1_sensor_adapter"]["ros__parameters"]

    assert config["odom_frame"] == "odin1_odom"
    assert config["imu_frame"] == "odin1_imu"
    assert config["lidar_frame"] == "odin1_lidar"
    assert config["output_cloud_topic"] == "/sensor/odin/cloud"
    assert config["output_odom_highfreq_topic"] == "/sensor/odin/odometry_highfreq"
    assert "publisher.publish(msg)" in source
    assert "msg.header.stamp = self.get_clock().now()" not in source
    assert "TransformBroadcaster" not in source


def test_tf_monitor_is_read_only_and_tracks_driver_direction():
    source = (PKG / "scripts" / "odin1_tf_monitor.py").read_text(encoding="utf-8")
    config = yaml.safe_load(
        (PKG / "config" / "odin1_tf_monitor.yaml").read_text(encoding="utf-8")
    )["odin1_tf_monitor"]["ros__parameters"]

    assert config["odom_frame"] == "odin1_odom"
    assert config["map_frame"] == "odin1_map"
    assert "self._edge_by_pair" in source
    assert '"odom_to_map"' in source
    assert "TransformBroadcaster" not in source
    assert "sendTransform" not in source


def test_default_competition_remains_odin_unread_and_overlay_stays_ignored():
    competition = PKG.parent / "sentry_bringup" / "launch" / "competition.launch.py"
    if competition.is_file():
        source = competition.read_text(encoding="utf-8")
        assert 'LaunchConfiguration("use_odin")' not in source
    ignore = PKG / "COLCON_IGNORE"
    if ignore.exists():
        assert ignore.is_file()
