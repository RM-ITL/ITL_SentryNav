# pyright: reportMissingImports=false, reportAttributeAccessIssue=false

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description() -> LaunchDescription:
    use_sim_time = LaunchConfiguration("use_sim_time")
    use_serial = LaunchConfiguration("use_serial")
    mock_serial = LaunchConfiguration("mock_serial")

    robot_state_publisher = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([
                FindPackageShare("sentry_description"),
                "launch",
                "robot_state_publisher.launch.py",
            ])
        ),
        launch_arguments={"use_sim_time": use_sim_time}.items(),
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            "use_sim_time",
            default_value="false",
            description="Use simulation clock for mock navigation bringup.",
        ),
        DeclareLaunchArgument(
            "use_serial",
            default_value="false",
            description="Enable physical serial hardware integration.",
        ),
        DeclareLaunchArgument(
            "use_odin",
            default_value="false",
            description="Reserved Odin opt-in switch; not started by this launch file.",
        ),
        DeclareLaunchArgument(
            "mock_serial",
            default_value="true",
            description="Use mock serial transport for dry-run verification.",
        ),
        robot_state_publisher,
        Node(
            package="sentry_frame_adapter",
            executable="frame_publisher_node",
            name="frame_publisher_node",
            output="screen",
            parameters=[{"use_sim_time": use_sim_time}],
        ),
        Node(
            package="sentry_frame_adapter",
            executable="twist_transformer_node",
            name="twist_transformer_node",
            output="screen",
            parameters=[{"use_sim_time": use_sim_time}],
        ),
        Node(
            package="sentry_bridge",
            executable="sentry_bridge_node",
            name="sentry_bridge",
            output="screen",
            parameters=[{
                "use_sim_time": use_sim_time,
                "use_serial": use_serial,
                "mock_serial": mock_serial,
            }],
        ),
    ])
