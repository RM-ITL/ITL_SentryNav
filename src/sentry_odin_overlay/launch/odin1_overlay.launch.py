"""Opt-in Odin1 driver and observation sidecar.

The Odin process is intentionally launched as a separate ``ros2 launch`` child.
This keeps the external driver's shutdown event local to its child launch and lets
an optional Odin failure leave the Mid360 parent launch running.
"""

import os

from ament_index_python.packages import (
    PackageNotFoundError,
    get_package_share_directory,
)
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    EmitEvent,
    ExecuteProcess,
    LogInfo,
    OpaqueFunction,
    RegisterEventHandler,
)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import FindExecutable, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def _as_bool(value: str) -> bool:
    return str(value).strip().lower() in ("1", "true", "yes", "on")


def _path(value: str) -> str:
    return os.path.abspath(os.path.expanduser(value.strip())) if value.strip() else ""


def _missing_driver_actions(required: bool) -> list:
    reason = (
        "odin_ros_driver is not discoverable. Source /opt/ros/humble, then the "
        "odin_ws install, then the opt-in SentryNav overlay."
    )
    if required:
        return [
            LogInfo(msg="[ERROR] " + reason),
            EmitEvent(event=Shutdown(reason="required Odin driver is unavailable")),
        ]
    return [LogInfo(msg="[WARN] " + reason + " Continuing with Mid360 only.")]


def _make_adapter_nodes(context, overlay_share: str, require_relocalization_tf: bool):
    use_sim_time = ParameterValue(LaunchConfiguration("use_sim_time"), value_type=bool)
    adapter_config = _path(LaunchConfiguration("adapter_config_file").perform(context))
    tf_config = _path(LaunchConfiguration("tf_config_file").perform(context))
    if not adapter_config:
        adapter_config = os.path.join(overlay_share, "config", "odin1_adapter.yaml")
    if not tf_config:
        tf_config = os.path.join(overlay_share, "config", "odin1_tf_monitor.yaml")

    adapter = Node(
        package="sentry_odin_overlay",
        executable="odin1_sensor_adapter.py",
        name="odin1_sensor_adapter",
        output="screen",
        parameters=[adapter_config, {"use_sim_time": use_sim_time}],
    )
    tf_monitor = Node(
        package="sentry_odin_overlay",
        executable="odin1_tf_monitor.py",
        name="odin1_tf_monitor",
        output="screen",
        parameters=[
            tf_config,
            {
                "use_sim_time": use_sim_time,
                "require_relocalization_tf": require_relocalization_tf,
            },
        ],
    )
    actions = []
    if _as_bool(LaunchConfiguration("start_adapter").perform(context)):
        actions.append(adapter)
    if _as_bool(LaunchConfiguration("start_tf_monitor").perform(context)):
        actions.append(tf_monitor)
    return actions


def _launch_setup(context, *args, **kwargs):
    del args, kwargs
    driver_mode = LaunchConfiguration("driver_mode").perform(context).strip().lower()
    required = _as_bool(LaunchConfiguration("require_driver").perform(context))
    start_driver = _as_bool(LaunchConfiguration("start_driver").perform(context))

    if driver_mode not in ("odom", "relocalization"):
        return [
            LogInfo(
                msg=(
                    f"[ERROR] unsupported driver_mode={driver_mode!r}; "
                    "use odom or relocalization"
                )
            ),
            EmitEvent(event=Shutdown(reason="invalid Odin driver mode")),
        ]

    try:
        odin_share = get_package_share_directory("odin_ros_driver")
    except PackageNotFoundError:
        odin_share = ""

    try:
        overlay_share = get_package_share_directory("sentry_odin_overlay")
    except PackageNotFoundError:
        # This should only occur when the launch file is executed from a source
        # tree rather than an installed opt-in package.
        overlay_share = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))

    require_relocalization_value = (
        LaunchConfiguration("require_relocalization_tf")
        .perform(context)
        .strip()
        .lower()
    )
    if require_relocalization_value == "auto":
        require_relocalization_tf = driver_mode == "relocalization"
    else:
        require_relocalization_tf = _as_bool(require_relocalization_value)

    actions = _make_adapter_nodes(
        context, overlay_share, require_relocalization_tf
    )
    if not start_driver:
        actions.insert(
            0,
            LogInfo(
                msg=(
                    "[INFO] Odin driver process disabled; observation nodes "
                    "remain active."
                )
            ),
        )
        return actions
    if not odin_share:
        return _missing_driver_actions(required) + actions

    config_file = _path(LaunchConfiguration("config_file").perform(context))
    if not config_file:
        config_name = (
            "control_odom.yaml"
            if driver_mode == "odom"
            else "control_relocalization.yaml"
        )
        config_file = os.path.join(odin_share, "config", config_name)
    driver_launch = (
        "odin1_odom.launch.py"
        if driver_mode == "odom"
        else "odin1_relocalization.launch.py"
    )
    command = [
        FindExecutable(name="ros2"),
        "launch",
        "odin_ros_driver",
        driver_launch,
        f"config_file:={config_file}",
        f"launch_rviz:={LaunchConfiguration('launch_rviz').perform(context)}",
    ]
    if driver_mode == "relocalization":
        map_file = _path(LaunchConfiguration("map_file").perform(context))
        map_dir = _path(LaunchConfiguration("map_dir").perform(context))
        command.append(f"map_file:={map_file}")
        command.append(f"map_dir:={map_dir}")

    driver_process = ExecuteProcess(
        cmd=command,
        output="screen",
        emulate_tty=True,
    )
    driver_exit_actions = [
        LogInfo(
            msg=(
                "[WARN] Odin child launch exited; /sensor/odin health will become "
                "degraded. The parent Mid360 chain is left running."
            )
        )
    ]
    if required:
        driver_exit_actions.append(
            EmitEvent(event=Shutdown(reason="required Odin driver child exited"))
        )
    actions.append(
        RegisterEventHandler(
            OnProcessExit(target_action=driver_process, on_exit=driver_exit_actions)
        )
    )
    actions.append(driver_process)
    return actions


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "driver_mode",
                default_value="odom",
                description="External Odin launch mode: odom or relocalization.",
            ),
            DeclareLaunchArgument(
                "config_file",
                default_value="",
                description=(
                    "Optional absolute Odin control YAML; empty selects the mode "
                    "default."
                ),
            ),
            DeclareLaunchArgument(
                "map_file",
                default_value="",
                description=(
                    "Optional Odin .bin map for relocalization; passed "
                    "unchanged."
                ),
            ),
            DeclareLaunchArgument(
                "map_dir",
                default_value="",
                description="Optional Odin map directory for relocalization selection.",
            ),
            DeclareLaunchArgument(
                "launch_rviz",
                default_value="false",
                description="Start the external Odin RViz process.",
            ),
            DeclareLaunchArgument(
                "start_driver",
                default_value="true",
                description="Start the external odin_ros_driver child launch.",
            ),
            DeclareLaunchArgument(
                "require_driver",
                default_value="true",
                description=(
                    "Fail this standalone launch if odin_ros_driver is unavailable "
                    "or exits."
                ),
            ),
            DeclareLaunchArgument(
                "start_adapter",
                default_value="true",
                description="Start the Odin message namespace adapter.",
            ),
            DeclareLaunchArgument(
                "start_tf_monitor",
                default_value="true",
                description="Start the read-only Odin TF monitor.",
            ),
            DeclareLaunchArgument(
                "require_relocalization_tf",
                default_value="auto",
                description=(
                    "Require raw odin1_odom -> odin1_map in TF health; auto enables it "
                    "for relocalization mode and disables it for odometry mode."
                ),
            ),
            DeclareLaunchArgument(
                "adapter_config_file",
                default_value="",
                description="Optional adapter parameter YAML.",
            ),
            DeclareLaunchArgument(
                "tf_config_file",
                default_value="",
                description="Optional TF monitor parameter YAML.",
            ),
            DeclareLaunchArgument("use_sim_time", default_value="false"),
            OpaqueFunction(function=_launch_setup),
        ]
    )
