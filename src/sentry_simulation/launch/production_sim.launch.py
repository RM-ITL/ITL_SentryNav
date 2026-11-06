"""First-trial software configuration with a generated, isolated PTY and static map."""
import math
import os
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, EmitEvent, IncludeLaunchDescription,
                            OpaqueFunction, RegisterEventHandler, GroupAction)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def setup(context):
    domain = int(os.environ.get('ROS_DOMAIN_ID', '0'))
    if not 1 <= domain <= 232 or not os.environ.get('IGN_PARTITION'):
        raise ValueError('production simulation requires a dedicated ROS_DOMAIN_ID (1..232) and IGN_PARTITION')
    output = Path(LaunchConfiguration('output_dir').perform(context)).expanduser().resolve()
    raw_radius = LaunchConfiguration('robot_radius').perform(context)
    radius = float(raw_radius) if raw_radius else None
    if radius is not None and (not math.isfinite(radius) or radius <= 0):
        raise ValueError('robot_radius must be finite and positive; enclosure is checked against the frozen model')
    if output.exists():
        raise ValueError('output_dir must be a new directory; preserve every attempt')
    output.mkdir(parents=True)
    package = Path(get_package_share_directory('sentry_simulation'))
    from sentry_bringup.entry import compile_entry, validate_entry
    from sentry_config.plan import materialize
    from sentry_config.application import default_configuration_path, prepare_report
    from sentry_config.plan import RunPlan
    config_file = context.launch_configurations.get('config', '') or str(default_configuration_path())
    request = dict(entry='production_sim')
    if radius is not None:
        request['robot_radius'] = radius
    plan=RunPlan(prepare_report(request, config_file=config_file)['plan'])
    radius = plan.document['request']['robot_radius']
    # Reject a data/policy/identity failure before the fixture can allocate a PTY
    # or start any business node. Deferred bridge/map resources are not initial roles.
    validate_entry(plan, installed=True, stage='initial')
    bundle=materialize(plan,output/'template')
    simulation=IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(package/'launch/planned_simulation.launch.py')),
        launch_arguments=dict(bundle=str(bundle),attempt_dir=str(output/'initial_attempt')).items())
    simulation=GroupAction(scoped=True,forwarding=False,actions=[simulation])
    fixture = Node(package='sentry_simulation', executable='sim_production_fixture',
        output='screen', parameters=[dict(use_sim_time=True, output_dir=str(output),
            robot_radius=radius, entry_bundle=str(bundle))])
    critical_exit = RegisterEventHandler(OnProcessExit(target_action=fixture,
        on_exit=[EmitEvent(event=Shutdown(reason='Production fixture exited; stopping owned simulation.'))]))
    return [critical_exit, fixture, simulation]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('output_dir', description='New persistent directory for this attempt'),
        DeclareLaunchArgument('robot_radius', default_value=''),
        DeclareLaunchArgument('config', default_value='', description='Explicit data; empty selects this installed workspace root config/tuning.yaml'),
        OpaqueFunction(function=setup)])
