"""Fixed ROS plan with the registered Gazebo resource owner; no plan query creates a PTY."""
from pathlib import Path
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from ament_index_python.packages import get_package_share_directory
from sentry_config.plan import load_bundle
from sentry_config.layout import simulation_runtime
from sentry_bringup.entry import validate_entry
from sentry_bringup.entry_runtime import emit_entry


def setup(context):
    extra = set(context.launch_configurations) - {"bundle", "attempt_dir", "config", "output_dir", "ros_namespace"}
    if extra or context.launch_configurations.get("ros_namespace", "") not in ("", "/"):
        raise ValueError("Raw plan overrides forbidden")
    bundle = LaunchConfiguration("bundle").perform(context)
    attempt_dir = LaunchConfiguration('attempt_dir').perform(context)
    if not bundle:
        from datetime import datetime
        from sentry_config.application import prepare_report, default_configuration_path
        config = context.launch_configurations.get('config') or str(default_configuration_path())
        requested_output = context.launch_configurations.get('output_dir')
        output = (Path(requested_output).expanduser().absolute() if requested_output else
                  default_configuration_path().parent.parent / 'outputs/simulation_plans' / datetime.now().strftime('%Y%m%d_%H%M%S_%f'))
        output.mkdir(parents=True, exist_ok=False)
        bundle = str(output / 'bundle')
        prepare_report({'entry': 'simulation'}, config_file=config, output=bundle)
        attempt_dir = attempt_dir or str(output / 'attempt')
    elif context.launch_configurations.get('config') or context.launch_configurations.get('output_dir'):
        raise ValueError('A frozen bundle cannot mix live configuration/preparation options')
    if not attempt_dir:
        raise ValueError('attempt_dir is required when consuming an existing bundle')
    plan = load_bundle(bundle)
    r = plan.document["request"]
    if r["entry"] not in ("simulation", "production_sim"):
        raise ValueError("Not a simulation plan")
    stage = "initial" if r["entry"] == "production_sim" else None
    validate_entry(plan, installed=True, stage=stage)
    # @3 freezes these configuration bytes in the bundle, not today's source/install.
    settings = simulation_runtime(Path(bundle) / 'resources/simulation_runtime')
    resources = plan.document['resources']
    def frozen_path(key):
        row = resources[key]
        return row['path'] if row['kind'] == 'reference' else str(Path(bundle) / 'resources' / key)
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            str(Path(get_package_share_directory("sentry_simulation")) / "launch/gazebo.launch.py")
        ),
        launch_arguments=dict(
            world=r["world"],
            frozen_world=frozen_path('simulation_world'),
            frozen_model=frozen_path('simulation_model'),
            frozen_drive=frozen_path('simulation_drive'),
            frozen_bridge=frozen_path('simulation_bridge'),
            headless="true",
            drive_profile="force",
            lidar_mount=r["mount"],
            body_profile="nominal_520" if r["entry"] == "production_sim" else "legacy",
            body_profile_file=str(Path(bundle) / 'resources/simulation_body'),
            runtime_config=str(Path(bundle) / 'resources/simulation_runtime'),
            sim_point_time_span_s=settings['point_time_span_s'],
            x_pose=settings['spawn']['x'], y_pose=settings['spawn']['y'],
            z_pose=settings['spawn']['z'], yaw=settings['spawn']['yaw'],
        ).items(),
    )
    return [gazebo, *emit_entry(bundle, attempt_dir, stage)]


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument("bundle", default_value=''),
            DeclareLaunchArgument("attempt_dir", default_value=''),
            DeclareLaunchArgument('config', default_value=''),
            DeclareLaunchArgument('output_dir', default_value=''),
            OpaqueFunction(function=setup),
        ]
    )
