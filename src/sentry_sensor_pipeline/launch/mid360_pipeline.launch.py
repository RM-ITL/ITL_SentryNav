"""Launch sentry_sensor_pipeline mid360_pipeline_node."""
# pyright: reportMissingImports=false, reportAttributeAccessIssue=false

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from sentry_config.components import DEFAULTS
from sentry_config.core import value_text
from sentry_config.launch import component_launch_parameters


def generate_launch_description() -> LaunchDescription:
    args = [
        DeclareLaunchArgument("use_sim_time", default_value=value_text(DEFAULTS["sensor"]["use_sim_time"])),
        DeclareLaunchArgument("require_custom_msg", default_value=value_text(DEFAULTS["sensor"]["require_custom_msg"])),
        DeclareLaunchArgument("input_custom_topic", default_value=value_text(DEFAULTS["sensor"]["input_custom_topic"])),
        DeclareLaunchArgument("output_custom_topic", default_value=value_text(DEFAULTS["sensor"]["output_custom_topic"])),
        DeclareLaunchArgument("input_cloud_frame", default_value=value_text(DEFAULTS["sensor"]["input_cloud_frame"])),
        DeclareLaunchArgument("input_imu_frame", default_value=value_text(DEFAULTS["sensor"]["input_imu_frame"])),
        DeclareLaunchArgument("max_measurement_age_s", default_value=value_text(DEFAULTS["sensor"]["max_measurement_age_s"])),
        DeclareLaunchArgument("max_future_s", default_value=value_text(DEFAULTS["sensor"]["max_future_s"])),
        DeclareLaunchArgument("max_scan_span_s", default_value=value_text(DEFAULTS["sensor"]["max_scan_span_s"])),
        DeclareLaunchArgument("input_cloud_topic", default_value=value_text(DEFAULTS["sensor"]["input_cloud_topic"])),
        DeclareLaunchArgument("input_imu_topic", default_value=value_text(DEFAULTS["sensor"]["input_imu_topic"])),
        DeclareLaunchArgument("output_cloud_topic", default_value=value_text(DEFAULTS["sensor"]["output_cloud_topic"])),
        DeclareLaunchArgument("output_imu_topic", default_value=value_text(DEFAULTS["sensor"]["output_imu_topic"])),
        DeclareLaunchArgument("output_health_topic", default_value=value_text(DEFAULTS["sensor"]["output_health_topic"])),
        DeclareLaunchArgument("output_imu_frame", default_value=value_text(DEFAULTS["sensor"]["output_imu_frame"])),
        DeclareLaunchArgument("expected_cloud_hz", default_value=value_text(DEFAULTS["sensor"]["expected_cloud_hz"])),
        DeclareLaunchArgument("expected_imu_hz", default_value=value_text(DEFAULTS["sensor"]["expected_imu_hz"])),
        DeclareLaunchArgument("min_cloud_hz", default_value=value_text(DEFAULTS["sensor"]["min_cloud_hz"])),
        DeclareLaunchArgument("min_imu_hz", default_value=value_text(DEFAULTS["sensor"]["min_imu_hz"])),
        DeclareLaunchArgument("window_s", default_value=value_text(DEFAULTS["sensor"]["window_s"])),
        DeclareLaunchArgument("health_publish_hz", default_value=value_text(DEFAULTS["sensor"]["health_publish_hz"])),
    ]

    node = Node(
        package="sentry_sensor_pipeline",
        executable="mid360_pipeline_node",
        name="mid360_pipeline_node",
        output="screen",
        parameters=[component_launch_parameters("sensor")],
    )

    return LaunchDescription([*args, node])
