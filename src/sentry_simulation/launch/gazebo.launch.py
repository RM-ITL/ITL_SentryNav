# pyright: reportMissingImports=false, reportAttributeAccessIssue=false

"""启动 Ignition Gazebo + spawn sentry 机器人 + ros_gz 桥接。

只负责"把传感器数据送上 ROS 话题"，不启动定位与导航——那两者由
sentry_bringup / sisyphus_nav 用与实车相同的 launch 启动，仿真不另开分支。

    ros2 launch sentry_simulation gazebo.launch.py
    ros2 launch sentry_simulation gazebo.launch.py headless:=false
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _launch_setup(context, *args, **kwargs):
    pkg_share = get_package_share_directory("sentry_simulation")

    world = LaunchConfiguration("world").perform(context)
    headless = LaunchConfiguration("headless").perform(context).lower()
    x_pose = LaunchConfiguration("x_pose").perform(context)
    y_pose = LaunchConfiguration("y_pose").perform(context)
    z_pose = LaunchConfiguration("z_pose").perform(context)
    yaw = LaunchConfiguration("yaw").perform(context)

    world_path = os.path.join(pkg_share, "worlds", f"{world}.sdf")
    if not os.path.isfile(world_path):
        available = sorted(
            os.path.splitext(f)[0]
            for f in os.listdir(os.path.join(pkg_share, "worlds"))
            if f.endswith(".sdf")
        )
        raise RuntimeError(
            f"仿真世界不存在: {world_path}。可用世界: {', '.join(available)}"
        )

    model_path = os.path.join(pkg_share, "models", "sentry", "model.sdf")
    if not os.path.isfile(model_path):
        raise RuntimeError(f"机器人模型不存在: {model_path}")

    # -s 表示 server-only（无 GUI）。沙盒/CI 环境无法渲染 GUI，且话题级断言不需要它。
    # -v 3 而不是 2：等级 2 会把 "MecanumDrive subscribing to twist messages on [...]"
    # 这类插件加载信息压掉。插件加载失败时症状是"话题有发布者但轮子不转"，没有这条
    # 日志就只能靠猜。3 级只多出 Msg 级别，不会淹没输出。
    gz_args = ["-r", "-v", "3"]
    if headless not in ("false", "0", "no", "off"):
        gz_args.insert(0, "-s")
    gz_args.append(world_path)

    gazebo = ExecuteProcess(
        cmd=["ign", "gazebo", *gz_args],
        output="screen",
        additional_env={
            # 让世界里的 model:// 引用能找到本包模型。
            "IGN_GAZEBO_RESOURCE_PATH": os.pathsep.join(
                filter(
                    None,
                    [
                        os.path.join(pkg_share, "models"),
                        os.path.join(pkg_share, "worlds"),
                        os.environ.get("IGN_GAZEBO_RESOURCE_PATH", ""),
                    ],
                )
            )
        },
    )

    spawn = Node(
        package="ros_gz_sim",
        executable="create",
        output="screen",
        arguments=[
            "-file", model_path,
            "-name", "sentry",
            "-allow_renaming", "true",
            "-x", x_pose,
            "-y", y_pose,
            "-z", z_pose,
            "-Y", yaw,
        ],
    )

    bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        name="sim_bridge",
        output="screen",
        parameters=[
            {
                "config_file": os.path.join(pkg_share, "config", "ros_gz_bridge.yaml"),
                "use_sim_time": True,
            }
        ],
    )

    # Ignition 点云缺 per-point `time` 字段，Point-LIO 的 VELO16 分支需要它才能走
    # given_offset_time=true 的正常去畸变路径；同时要滤掉 ±inf 的无回波占位点。
    cloud_adapter = Node(
        package="sentry_simulation",
        executable="sim_cloud_adapter",
        name="sim_cloud_adapter",
        output="screen",
        parameters=[
            {
                "input_topic": "/livox/lidar/pointcloud_raw",
                "output_topic": "/livox/lidar/pointcloud",
                "scan_period": 0.1,
                "use_sim_time": True,
            }
        ],
    )

    return [gazebo, spawn, bridge, cloud_adapter]


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "world",
                default_value="height_gate_test",
                description="worlds/ 下的世界名（不含 .sdf）。",
            ),
            DeclareLaunchArgument(
                "headless",
                default_value="true",
                description="true 时用 ign gazebo -s 无头运行；沙盒/CI 必须为 true。",
            ),
            DeclareLaunchArgument("x_pose", default_value="0.0"),
            DeclareLaunchArgument("y_pose", default_value="0.0"),
            # 轮子半径 0.06，底盘半高 0.06，落地时 base_footprint 应在 z=0；
            # 给 5 cm 余量让物理引擎自行沉降，避免初始穿模弹跳。
            DeclareLaunchArgument("z_pose", default_value="0.05"),
            DeclareLaunchArgument("yaw", default_value="0.0"),
            OpaqueFunction(function=_launch_setup),
        ]
    )
