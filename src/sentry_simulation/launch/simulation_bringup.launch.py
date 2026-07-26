# pyright: reportMissingImports=false, reportAttributeAccessIssue=false

"""一条命令起完整仿真导航链。

组成（顺序即依赖顺序）：
  1. sentry_simulation.gazebo         —— Ignition + spawn + 桥接 + 点云适配
  2. sentry_sensor_pipeline           —— IMU frame 规范化（与实车同一条代码路径）
  3. sentry_localization.localization —— Point-LIO + pose_adapter（仿真专用 point_lio 配置）
  4. sisyphus_nav.sisyphus_bringup    —— terrain 障碍链 + Nav2

刻意复用实车 launch 而不为仿真另写一套：仿真的价值全在于"跑的是实车那条链"。
唯一的仿真专属件是 gazebo.launch.py 与 point_lio_mid360_simulation.yaml，后者只改
输入接口（CustomMsg -> PointCloud2），状态估计参数与实车一致。

    ros2 launch sentry_simulation simulation_bringup.launch.py
    ros2 launch sentry_simulation simulation_bringup.launch.py headless:=false use_rviz:=true
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    TimerAction,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description() -> LaunchDescription:
    pkg_share = get_package_share_directory("sentry_simulation")

    world = LaunchConfiguration("world")
    headless = LaunchConfiguration("headless")
    use_rviz = LaunchConfiguration("use_rviz")

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(pkg_share, "launch", "gazebo.launch.py")),
        launch_arguments={"world": world, "headless": headless}.items(),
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
        launch_arguments={"use_sim_time": "true"}.items(),
    )

    localization = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution(
                [FindPackageShare("sentry_localization"), "launch", "localization.launch.py"]
            )
        ),
        launch_arguments={
            "use_sim_time": "true",
            # 仿真没有先验 PCD，用 lio_only 发恒等 map->odom。
            "localization_mode": "lio_only",
            "point_lio_cfg": PathJoinSubstitution(
                [
                    FindPackageShare("sentry_localization"),
                    "config",
                    "point_lio_mid360_simulation.yaml",
                ]
            ),
        }.items(),
    )

    navigation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution(
                [FindPackageShare("sisyphus_nav"), "launch", "sisyphus_bringup.launch.py"]
            )
        ),
        launch_arguments={
            "use_sim_time": "true",
            "start_terrain_obstacles": "true",
            # 定位由上面的 localization 独占，避免两处都起 Point-LIO。
            "start_localization": "false",
            "start_robot_state_publisher": "true",
            "use_rviz": use_rviz,
        }.items(),
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument("world", default_value="height_gate_test"),
            DeclareLaunchArgument("headless", default_value="true"),
            DeclareLaunchArgument("use_rviz", default_value="false"),
            gazebo,
            # 传感器与定位要等 Gazebo 起好 /clock：use_sim_time 的节点在拿到第一个
            # /clock 之前时间恒为 0，此时启动的 TF 全部落在"过去"，容差判定会失败。
            TimerAction(period=6.0, actions=[sensor_pipeline]),
            TimerAction(period=8.0, actions=[localization]),
            # Nav2 lifecycle 要等 Point-LIO 出第一帧 odom，否则 costmap 激活时查不到 TF。
            TimerAction(period=16.0, actions=[navigation]),
        ]
    )
