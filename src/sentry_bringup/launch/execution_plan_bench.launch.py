"""Explicit held/mock execution-fragment consumer; not a navigation entry."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from sentry_bringup.execution_plan import emit_bench


def setup(context):
    allowed = {'bundle'}
    # The bench accepts exactly a bundle, never raw node/profile overrides.
    # launch's internal context keys are not public CLI overrides.
    forbidden = set(context.launch_configurations) - allowed - {'ros_namespace'}
    if forbidden or context.launch_configurations.get('ros_namespace', '') not in ('', '/'):
        raise ValueError('Execution plan cannot be mixed with raw launch overrides: ' + str(sorted(forbidden)))
    return emit_bench(LaunchConfiguration('bundle').perform(context))


def generate_launch_description():
    return LaunchDescription([DeclareLaunchArgument('bundle'), OpaqueFunction(function=setup)])
