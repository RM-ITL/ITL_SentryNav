"""Thin ROS launch bindings. All types, bounds and numeric defaults use the pure resolver."""
from pathlib import Path

from launch import Substitution
from launch.substitutions import LaunchConfiguration
from launch.utilities import normalize_to_list_of_substitutions, perform_substitutions
from launch_ros.parameter_descriptions import ParameterValue

from .core import ConfigRepository, load_yaml, typed_equal, value_text
from .navigation import validation_parameters
from .schema import BINDINGS, SPECS, parse_text
from .execution import STRUCTURAL_DEFAULTS


class TuningArgument(Substitution):
    def __init__(self, key, argument, config):
        super().__init__()
        self.key, self.argument, self.config = key, argument, config

    def perform(self, context):
        raw = LaunchConfiguration(self.argument, default=self.config.text(self.key)).perform(context)
        return value_text(parse_text(self.key, raw))

    def describe(self):
        return f"validated {self.argument} -> {self.key}"


def launch_parameters(group, config):
    return {name: ParameterValue(TuningArgument(key, name, config), value_type=SPECS[key].kind)
            for name, key in BINDINGS[group].items()}


def execution_launch_parameters(group, config):
    """Same explicit structural and tuning parameter set used by scoped plans."""
    return {**{name: ParameterValue(LaunchConfiguration(name, default=value_text(value)),
                                   value_type=type(value))
               for name, value in STRUCTURAL_DEFAULTS[group].items()},
            **launch_parameters(group, config)}


def component_launch_parameters(role, tuning=None):
    from .components import component_parameters
    values = component_parameters(role, tuning)
    aliases = {'fake_base_frame': 'base_frame', 'lio_body_frame': 'lio_body_frame',
               'expected_lio_parent_frame_id': 'expected_lio_parent_frame_id',
               'expected_lio_child_frame_id': 'expected_lio_child_frame_id'}
    constants = {'lvx_file_path'} if role == 'livox' else (
        {'output_odom_topic', 'health_topic', 'z_offset'} if role == 'pose' else set())
    result = {name: value if name in constants else ParameterValue(
        LaunchConfiguration(aliases.get(name, name), default=value_text(value)), value_type=type(value))
              for name, value in values.items()}
    if role == 'pose':
        result.update(launch_parameters('pose_adapter', tuning))
    return result


class ValidationLimit(Substitution):
    """Shared hardware/simulation legacy-validation policy, without numbers in launch code."""
    def __init__(self, key, repository=None):
        super().__init__()
        repository = repository if repository is not None else ConfigRepository()
        self.key = key
        self.regular = repository.resolve("competition")
        self.validation = repository.resolve("first_trial")

    def perform(self, context):
        raw = LaunchConfiguration("legacy_nav_validation", default="false").perform(context).lower()
        if raw not in ("true", "false", "1", "0"):
            raise ValueError("legacy_nav_validation must be true/false/1/0")
        config = self.validation if raw in ("true", "1") else self.regular
        return config.text(self.key)

    def describe(self):
        return f"competition/first_trial: {self.key}"


class CheckedValidationFile(Substitution):
    """Reject a partial rebuild that paired new gate limits with an old controller overlay."""
    def __init__(self, path, repository=None):
        super().__init__()
        self.path = normalize_to_list_of_substitutions(path)
        repository = repository if repository is not None else ConfigRepository()
        self.expected = validation_parameters(repository.resolve("first_trial"))

    def perform(self, context):
        path = Path(perform_substitutions(context, self.path))
        if not typed_equal(load_yaml(path.read_text()), self.expected):
            raise RuntimeError("Installed validation YAML differs from sentry_config; generate and "
                               "rebuild sentry_config + sisyphus_nav before starting: " + str(path))
        return str(path)

    def describe(self):
        return "first-trial validation YAML checked against installed tuning profile"
