# pyright: reportMissingImports=false, reportAttributeAccessIssue=false
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "use_serial",
                default_value="false",
                description="Enable physical serial hardware integration.",
            ),
            DeclareLaunchArgument(
                "use_odin",
                default_value="false",
                description="Enable Odin hardware integration.",
            ),
            DeclareLaunchArgument(
                "mock_serial",
                default_value="true",
                description="Use mock serial transport in phase 1.",
            ),
            DeclareLaunchArgument(
                "start_legacy_decision",
                default_value="false",
                description="Start the legacy symlinked sentry_decision binary.",
            ),
            Node(
                package="sentry_decision",
                executable="sentry_decision_node",
                name="sentry_decision",
                output="screen",
                condition=IfCondition(LaunchConfiguration("start_legacy_decision")),
            ),
        ]
    )
