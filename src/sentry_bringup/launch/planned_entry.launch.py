"""Consume one validated entry bundle, with no raw parameter/profile fallback."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from sentry_bringup.entry_runtime import emit_entry


def setup(context):
    extra = set(context.launch_configurations) - {"bundle", "attempt_dir", "stage", "ros_namespace"}
    if extra or context.launch_configurations.get("ros_namespace", "") not in ("", "/"):
        raise ValueError("Plan cannot be mixed with raw overrides/namespace: " + str(extra))
    return emit_entry(
        LaunchConfiguration("bundle").perform(context),
        LaunchConfiguration("attempt_dir").perform(context),
        LaunchConfiguration("stage").perform(context) or None,
    )


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument("bundle"),
            DeclareLaunchArgument("attempt_dir"),
            DeclareLaunchArgument("stage", default_value=""),
            OpaqueFunction(function=setup),
        ]
    )
