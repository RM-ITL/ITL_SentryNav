# pyright: reportMissingImports=false, reportAttributeAccessIssue=false

"""启动 IMU 物理一致性判据的最小环境。

只包含 Gazebo、传感器契约层和 sim_chassis_executor；不启动 Point-LIO、terrain 或
Nav2，避免被测传感器链与估计器输出互相证明。

    ros2 launch sentry_simulation imu_consistency_bringup.launch.py
    ros2 run sentry_simulation verify_imu_consistency --ros-args -p use_sim_time:=true
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from sentry_config.layout import simulation_runtime


def generate_launch_description() -> LaunchDescription:
    pkg_share = get_package_share_directory("sentry_simulation")
    settings = simulation_runtime(os.path.join(pkg_share, 'config', 'runtime.yaml'))

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(pkg_share, "launch", "gazebo.launch.py")),
        launch_arguments={
            "world": LaunchConfiguration("world"),
            "headless": LaunchConfiguration("headless"),
            "drive_profile": LaunchConfiguration("drive_profile"),
            "lidar_mount": LaunchConfiguration("lidar_mount"),
            "sim_point_time_span_s": LaunchConfiguration("sim_point_time_span_s"),
        }.items(),
    )

    sensor_pipeline = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution(
                [
                    FindPackageShare("sentry_sensor_pipeline"),
                    "launch",
                    "mid360_pipeline.launch.py",
                ]
            )
        ),
        launch_arguments={"use_sim_time": "true", "require_custom_msg": "false"}.items(),
    )

    chassis_executor = Node(
        package="sentry_simulation",
        executable="sim_chassis_executor",
        name="sim_chassis_executor",
        output="screen",
        parameters=[
            PathJoinSubstitution([FindPackageShare('sentry_simulation'), 'config', 'executor.yaml']),
            {
                "use_sim_time": True,
                "input_topic": "/cmd_vel_sim",
                "output_topic": "/cmd_vel_chassis_sim",
                "joint_states_topic": "/sim/joint_states",
                "gimbal_joint_name": "chassis_to_big_yaw",
            }
        ],
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument("world", default_value="height_gate_test"),
            DeclareLaunchArgument("headless", default_value="true"),
            DeclareLaunchArgument("drive_profile", default_value="force"),
            DeclareLaunchArgument(
                "lidar_mount",
                default_value="legacy",
                choices=["legacy", "inverted_520"],
                description="雷达安装 preset（legacy/inverted_520），选择 SDF 模型。",
            ),
            DeclareLaunchArgument("sim_point_time_span_s", default_value=settings['point_time_span_s']),
            gazebo,
            TimerAction(period=4.0, actions=[sensor_pipeline]),
            TimerAction(period=6.0, actions=[chassis_executor]),
        ]
    )
