"""ROS launch substitutions evaluated without starting any node or device."""
from pathlib import Path
import sys

import pytest
import yaml
from launch import LaunchContext
from launch_ros.utilities import evaluate_parameters, normalize_parameters

PACKAGE = Path(__file__).parents[1]
WORKSPACE = PACKAGE.parents[1]
sys.path.insert(0, str(PACKAGE))
from sentry_config.core import ConfigRepository
from sentry_config.launch import CheckedValidationFile, ValidationLimit, launch_parameters
from sentry_config.navigation import validation_parameters


@pytest.mark.parametrize("group", ["adapter", "gate", "bridge", "pose_adapter", "gicp"])
def test_launch_aliases_deliver_identically_typed_defaults(group):
    config = ConfigRepository(WORKSPACE / "config").resolve("competition")
    context = LaunchContext()
    result = evaluate_parameters(context, normalize_parameters([launch_parameters(group, config)]))[0]
    assert result == config.node_parameters(group)
    assert all(type(result[key]) is type(value) for key, value in config.node_parameters(group).items())


@pytest.mark.parametrize("group", ["adapter", "gate", "bridge"])
def test_explicit_ros_argument_replaces_shared_default(group):
    config = ConfigRepository(WORKSPACE / "config").resolve("competition")
    context = LaunchContext()
    context.launch_configurations["cmd_vel_timeout_s"] = "0.15"
    parameters = normalize_parameters([launch_parameters(group, config)])
    assert evaluate_parameters(context, parameters)[0]["cmd_vel_timeout_s"] == .15


@pytest.mark.parametrize("group", ["adapter", "gate", "bridge"])
@pytest.mark.parametrize("raw", ["nan", "inf", "true", "-1"])
def test_launch_cannot_bypass_numeric_validation(group, raw):
    config = ConfigRepository(WORKSPACE / "config").resolve("competition")
    context = LaunchContext()
    context.launch_configurations["cmd_vel_timeout_s"] = raw
    with pytest.raises(ValueError):
        evaluate_parameters(context, normalize_parameters([launch_parameters(group, config)]))


@pytest.mark.parametrize("flag,expected", [("true", (.35, 0.)), ("1", (.35, 0.)),
                                           ("false", (-1., -1.)), ("0", (-1., -1.))])
def test_hardware_and_sim_share_validation_limits(flag, expected):
    repository = ConfigRepository(WORKSPACE / "config")
    context = LaunchContext()
    context.launch_configurations["legacy_nav_validation"] = flag
    actual = tuple(float(ValidationLimit(key, repository).perform(context)) for key in
                   ("execution.gate.max_planar_speed_mps", "execution.gate.max_angular_speed_radps"))
    assert actual == expected


def test_invalid_validation_flag_is_not_silently_false():
    repository = ConfigRepository(WORKSPACE / "config")
    context = LaunchContext()
    context.launch_configurations["legacy_nav_validation"] = "flase"
    with pytest.raises(ValueError):
        ValidationLimit("execution.gate.max_planar_speed_mps", repository).perform(context)


def test_partial_install_rejected_before_controller_starts(tmp_path):
    repository = ConfigRepository(WORKSPACE / "config")
    data = validation_parameters(repository.resolve("first_trial"))
    path = tmp_path / "validation.yaml"
    path.write_text(yaml.safe_dump(data))
    value = CheckedValidationFile(str(path), repository)
    assert value.perform(LaunchContext()) == str(path)
    data["controller_server"]["ros__parameters"]["FollowPath"]["vx_max"] = .4
    path.write_text(yaml.safe_dump(data))
    with pytest.raises(RuntimeError, match="rebuild"):
        value.perform(LaunchContext())
