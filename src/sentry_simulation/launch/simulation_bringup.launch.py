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

    # 控制下行。没有这一段，Nav2 的速度停在 /cmd_vel_nav2_result，车不动，
    # Point-LIO 永远观测到静止，整个"规划→运动→重新观测"的环是断的——
    # 于是 MPPI 输出是否合理、goal checker 能否判成功、避障是否真的避、
    # TF 在运动中是否还成立，全都验不到。
    #
    # 复用实车的 cmd_vel_adapter（同一个节点、同一套 TF 查询与失效语义），
    # 只把输出话题重映射到仿真桥的 /cmd_vel_sim。实车上这里接的是
    # sentry_bridge（当前 mock，收下即丢弃）。
    cmd_vel_adapter = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution(
                [
                    FindPackageShare("sentry_frame_adapter"),
                    "launch",
                    "cmd_vel_adapter.launch.py",
                ]
            )
        ),
        launch_arguments={
            "use_sim_time": "true",
            "output_cmd_vel_topic": "/cmd_vel_sim",
        }.items(),
    )

    # ⚠ robot_state_publisher 必须**最先**起，不能留给 sisyphus_bringup。
    # 它发布 URDF 的静态 TF（含 big_yaw_link）。pose_adapter 与 cmd_vel_adapter 都要查
    # 这条链：前者查 big_yaw_link <- mid360_imu_frame 才能算外参，后者查
    # fake_yaw_base <- big_yaw_link 才能旋转速度。若 RSP 起得比它们晚（原先跟在
    # sisyphus_bringup 里、t=16 s 才起），两个 adapter 会停在
    # 'big_yaw_link does not exist' 的等待态，cmd_vel_adapter 按失效语义持续输出**零速**
    # ——实测 501 条消息全为 0，Nav2 因此永远 "Failed to make progress"。
    robot_state_publisher = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution(
                [
                    FindPackageShare("sentry_description"),
                    "launch",
                    "robot_state_publisher.launch.py",
                ]
            )
        ),
        launch_arguments={"use_sim_time": "true"}.items(),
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
            # RSP 已在本文件最先启动，这里不能再起一份（两个 RSP 会重复发同一批静态 TF）。
            "start_robot_state_publisher": "false",
            "use_rviz": use_rviz,
            # 必须显式传：sisyphus_bringup 在 rviz_config 为空时会去找
            # nav2_bringup/rviz/nav2_default_view.rviz，而本机并未安装 nav2_bringup，
            # 于是它 fallback 成空字符串、RViz 以无配置启动——开出来是一个只有 Grid 的
            # 空白窗口，看不到 TF、机器人、costmap 和路径。指向本仓自己的配置。
            "rviz_config": LaunchConfiguration("rviz_config"),
        }.items(),
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument("world", default_value="height_gate_test"),
            DeclareLaunchArgument("headless", default_value="true"),
            DeclareLaunchArgument("use_rviz", default_value="false"),
            DeclareLaunchArgument(
                "rviz_config",
                default_value=PathJoinSubstitution(
                    [FindPackageShare("sisyphus_nav"), "rviz", "remote_navigation.rviz"]
                ),
                description=(
                    "RViz 配置。默认用本仓的 remote_navigation.rviz（Fixed Frame=map，"
                    "含 TF/机器人/地图/costmap/plan）。留空会退化成无配置的空白 RViz。"
                ),
            ),
            gazebo,
            # RSP 紧随 Gazebo：它只发 URDF 静态 TF，不依赖任何运行时数据，越早越好。
            # 晚于两个 adapter 会让它们卡在等待 big_yaw_link 的状态（见上方注释）。
            TimerAction(period=4.0, actions=[robot_state_publisher]),
            # 传感器与定位要等 Gazebo 起好 /clock：use_sim_time 的节点在拿到第一个
            # /clock 之前时间恒为 0，此时启动的 TF 全部落在"过去"，容差判定会失败。
            TimerAction(period=6.0, actions=[sensor_pipeline]),
            TimerAction(period=8.0, actions=[localization]),
            # cmd_vel_adapter 要等 pose_adapter 发出 fake_yaw_base->big_yaw_link，
            # 否则它会在 TF 不可用时持续输出零速并刷 tf_unavailable 诊断。
            TimerAction(period=12.0, actions=[cmd_vel_adapter]),
            # Nav2 lifecycle 要等 Point-LIO 出第一帧 odom，否则 costmap 激活时查不到 TF。
            TimerAction(period=16.0, actions=[navigation]),
        ]
    )
