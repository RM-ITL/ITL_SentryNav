"""Launch livox_ros_driver2 with本仓 mid360_livox.json (IP=192.168.1.3, host=192.168.1.50).

本仓 fork 自 pb2025 `msg_MID360_local_launch.py`，但用本仓 config（不依赖 ITL_SentryUpstream 的 _local.json）。

frame_id 设为 `mid360_frame`，用于 PointCloud2/CustomMsg 点云标签。当前上游驱动的
原始 IMU 标签仍硬编码为 `livox_frame`，由 mid360_pipeline 边界层规范化为
`mid360_imu_frame`；本参数不控制 IMU 标签。
"""
# pyright: reportMissingImports=false, reportAttributeAccessIssue=false

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    default_config = os.path.join(
        get_package_share_directory("sentry_sensor_pipeline"),
        "config",
        "mid360_livox.json",
    )

    args = [
        DeclareLaunchArgument(
            "user_config_path",
            default_value=default_config,
            description="livox driver user config json (lidar IP / host IP).",
        ),
        DeclareLaunchArgument(
            "frame_id",
            default_value="mid360_frame",
            description="frame_id stamped on PointCloud2/CustomMsg lidar output; it does not control raw IMU labels.",
        ),
        DeclareLaunchArgument("publish_freq", default_value="10.0"),
        DeclareLaunchArgument("xfer_format", default_value="4"),
        DeclareLaunchArgument("multi_topic", default_value="0"),
        DeclareLaunchArgument("data_src", default_value="0"),
        DeclareLaunchArgument("output_data_type", default_value="0"),
        DeclareLaunchArgument("cmdline_input_bd_code", default_value="livox0000000001"),
    ]

    livox_driver = Node(
        package="livox_ros_driver2",
        executable="livox_ros_driver2_node",
        name="livox_lidar_publisher",
        output="screen",
        parameters=[
            {
                "xfer_format": LaunchConfiguration("xfer_format"),
                "multi_topic": LaunchConfiguration("multi_topic"),
                "data_src": LaunchConfiguration("data_src"),
                "publish_freq": LaunchConfiguration("publish_freq"),
                "output_data_type": LaunchConfiguration("output_data_type"),
                "frame_id": LaunchConfiguration("frame_id"),
                "lvx_file_path": "/home/livox/livox_test.lvx",
                "user_config_path": LaunchConfiguration("user_config_path"),
                "cmdline_input_bd_code": LaunchConfiguration("cmdline_input_bd_code"),
            }
        ],
    )

    return LaunchDescription([*args, livox_driver])
