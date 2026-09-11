"""Launch sentry_sensor_pipeline mid360_pipeline_node."""
# pyright: reportMissingImports=false, reportAttributeAccessIssue=false

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    args = [
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        DeclareLaunchArgument("require_custom_msg", default_value="true"),
        DeclareLaunchArgument("input_custom_topic", default_value="/livox/lidar"),
        DeclareLaunchArgument("output_custom_topic", default_value="/sensor/mid360/lidar"),
        DeclareLaunchArgument("input_cloud_frame", default_value="mid360_frame"),
        DeclareLaunchArgument("input_imu_frame", default_value="livox_frame"),
        DeclareLaunchArgument("max_measurement_age_s", default_value="0.5"),
        DeclareLaunchArgument("max_future_s", default_value="0.05"),
        DeclareLaunchArgument("max_scan_span_s", default_value="0.2"),
        DeclareLaunchArgument("input_cloud_topic", default_value="/livox/lidar/pointcloud"),
        DeclareLaunchArgument("input_imu_topic", default_value="/livox/imu"),
        DeclareLaunchArgument("output_cloud_topic", default_value="/sensor/mid360/cloud"),
        DeclareLaunchArgument("output_imu_topic", default_value="/sensor/mid360/imu"),
        DeclareLaunchArgument("output_health_topic", default_value="/sensor/mid360/health"),
        DeclareLaunchArgument("output_imu_frame", default_value="mid360_imu_frame"),
        DeclareLaunchArgument("expected_cloud_hz", default_value="10.0"),
        DeclareLaunchArgument("expected_imu_hz", default_value="200.0"),
        DeclareLaunchArgument("min_cloud_hz", default_value="5.0"),
        DeclareLaunchArgument("min_imu_hz", default_value="100.0"),
        DeclareLaunchArgument("window_s", default_value="1.0"),
        DeclareLaunchArgument("health_publish_hz", default_value="10.0"),
    ]

    node = Node(
        package="sentry_sensor_pipeline",
        executable="mid360_pipeline_node",
        name="mid360_pipeline_node",
        output="screen",
        parameters=[
            {
                "use_sim_time": LaunchConfiguration("use_sim_time"),
                "require_custom_msg": LaunchConfiguration("require_custom_msg"),
                "input_custom_topic": LaunchConfiguration("input_custom_topic"),
                "output_custom_topic": LaunchConfiguration("output_custom_topic"),
                "input_cloud_frame": LaunchConfiguration("input_cloud_frame"),
                "input_imu_frame": LaunchConfiguration("input_imu_frame"),
                "max_measurement_age_s": LaunchConfiguration("max_measurement_age_s"),
                "max_future_s": LaunchConfiguration("max_future_s"),
                "max_scan_span_s": LaunchConfiguration("max_scan_span_s"),
                "input_cloud_topic": LaunchConfiguration("input_cloud_topic"),
                "input_imu_topic": LaunchConfiguration("input_imu_topic"),
                "output_cloud_topic": LaunchConfiguration("output_cloud_topic"),
                "output_imu_topic": LaunchConfiguration("output_imu_topic"),
                "output_health_topic": LaunchConfiguration("output_health_topic"),
                "output_imu_frame": LaunchConfiguration("output_imu_frame"),
                "expected_cloud_hz": LaunchConfiguration("expected_cloud_hz"),
                "expected_imu_hz": LaunchConfiguration("expected_imu_hz"),
                "min_cloud_hz": LaunchConfiguration("min_cloud_hz"),
                "min_imu_hz": LaunchConfiguration("min_imu_hz"),
                "window_s": LaunchConfiguration("window_s"),
                "health_publish_hz": LaunchConfiguration("health_publish_hz"),
            }
        ],
    )

    return LaunchDescription([*args, node])
