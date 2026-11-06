# pyright: reportMissingImports=false, reportAttributeAccessIssue=false

"""启动 Ignition Gazebo + spawn sentry 机器人 + ros_gz 桥接。

只负责"把传感器数据送上 ROS 话题"，不启动定位与导航——那两者由
sentry_bringup / sisyphus_nav 用与实车相同的 launch 启动，仿真不另开分支。

    ros2 launch sentry_simulation gazebo.launch.py
    ros2 launch sentry_simulation gazebo.launch.py headless:=false
"""

import math
import os
import xml.etree.ElementTree as ET
from pathlib import Path

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription, Substitution
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from sentry_config.layout import simulation_runtime, body_profile
from sentry_config.plan import stable_read

DRIVE_PLUGIN_BEGIN = "<!-- DRIVE_PLUGIN_BEGIN -->"
DRIVE_PLUGIN_END = "<!-- DRIVE_PLUGIN_END -->"
class RuntimeSetting(Substitution):
    """Resolve defaults only when requested; planned launches supply frozen settings."""
    def __init__(self, *keys):
        super().__init__()
        self.keys = keys

    def perform(self, context):
        filename = LaunchConfiguration('runtime_config', default=str(
            Path(get_package_share_directory('sentry_simulation')) / 'config/runtime.yaml')).perform(context)
        value = simulation_runtime(filename)
        for key in self.keys:
            value = value[key]
        return str(value)

LIDAR_MOUNT_MODEL_DIRS = {
    "legacy": "sentry",
    "inverted_520": "sentry_inverted",
}


def _model_dir_for_lidar_mount(lidar_mount: str) -> str:
    try:
        return LIDAR_MOUNT_MODEL_DIRS[lidar_mount]
    except KeyError as error:
        valid = " 或 ".join(LIDAR_MOUNT_MODEL_DIRS)
        raise RuntimeError(
            f"lidar_mount 只能是 {valid}，实际为: {lidar_mount}"
        ) from error


def _parse_point_time_span_s(raw_value: str) -> float:
    try:
        span_s = float(raw_value)
    except ValueError as error:
        raise RuntimeError(
            f"sim_point_time_span_s 必须是有限正数，实际为: {raw_value!r}"
        ) from error
    if not math.isfinite(span_s) or span_s <= 0.0:
        raise RuntimeError(f"sim_point_time_span_s 必须是有限正数，实际为: {raw_value!r}")
    return span_s


def _force_profile_model_xml(model_path: str, pkg_share: str, fragment_path=None) -> str:
    """只把默认 VelocityControl 插件块替换成力控块，其余模型逐字保持。"""
    model_xml = Path(model_path).read_text(encoding="utf-8")
    begin = model_xml.find(DRIVE_PLUGIN_BEGIN)
    end = model_xml.find(DRIVE_PLUGIN_END, begin)
    if begin < 0 or end < 0:
        raise RuntimeError("model.sdf 缺少唯一的 DRIVE_PLUGIN_BEGIN/END 标记")
    if model_xml.find(DRIVE_PLUGIN_BEGIN, begin + 1) >= 0:
        raise RuntimeError("model.sdf 出现多个 DRIVE_PLUGIN_BEGIN，拒绝猜测替换范围")
    if model_xml.find(DRIVE_PLUGIN_END, end + 1) >= 0:
        raise RuntimeError("model.sdf 出现多个 DRIVE_PLUGIN_END，拒绝猜测替换范围")
    content_begin = begin + len(DRIVE_PLUGIN_BEGIN)

    fragment_path = fragment_path or os.path.join(pkg_share, "config", "force_control_plugin.sdf")
    if not os.path.isfile(fragment_path):
        raise RuntimeError(f"力控 profile 插件片段不存在: {fragment_path}")
    fragment = Path(fragment_path).read_text(encoding="utf-8").strip()
    return model_xml[:content_begin] + "\n" + fragment + "\n    " + model_xml[end:]


def _body_profile_model_xml(xml, profile, profile_path=None):
    if profile == "legacy":
        return xml
    if profile != "nominal_520":
        raise RuntimeError("unknown simulation body profile: " + profile)
    model = ET.fromstring(xml)
    chassis = model.find("model/link[@name='chassis']")
    if chassis is None:
        raise RuntimeError("simulation model lacks chassis")
    profile_path = profile_path or Path(get_package_share_directory('sentry_simulation')) / 'config/body_profiles.yaml'
    dimensions = body_profile(stable_read(profile_path, max_bytes=1024 * 1024))
    for element in chassis.findall("collision/geometry/box/size") + chassis.findall("visual/geometry/box/size"):
        old = element.text.split()
        element.text = f"{dimensions['x']} {dimensions['y']} " + old[2]
    return ET.tostring(model, encoding="unicode")


def _launch_setup(context, *args, **kwargs):
    pkg_share = get_package_share_directory("sentry_simulation")

    world = LaunchConfiguration("world").perform(context)
    headless = LaunchConfiguration("headless").perform(context).lower()
    x_pose = LaunchConfiguration("x_pose").perform(context)
    y_pose = LaunchConfiguration("y_pose").perform(context)
    z_pose = LaunchConfiguration("z_pose").perform(context)
    yaw = LaunchConfiguration("yaw").perform(context)
    drive_profile = LaunchConfiguration("drive_profile").perform(context).lower()
    lidar_mount = LaunchConfiguration("lidar_mount").perform(context)
    point_time_span_s = _parse_point_time_span_s(
        LaunchConfiguration("sim_point_time_span_s").perform(context)
    )

    world_path = context.launch_configurations.get('frozen_world') or os.path.join(pkg_share, "worlds", f"{world}.sdf")
    if not os.path.isfile(world_path):
        available = sorted(
            os.path.splitext(f)[0]
            for f in os.listdir(os.path.join(pkg_share, "worlds"))
            if f.endswith(".sdf")
        )
        raise RuntimeError(
            f"仿真世界不存在: {world_path}。可用世界: {', '.join(available)}"
        )

    model_dir = _model_dir_for_lidar_mount(lidar_mount)
    model_path = context.launch_configurations.get('frozen_model') or os.path.join(pkg_share, "models", model_dir, "model.sdf")
    if not os.path.isfile(model_path):
        raise RuntimeError(f"机器人模型不存在: {model_path}")
    if drive_profile not in ("velocity", "force"):
        raise RuntimeError(
            f"drive_profile 只能是 velocity 或 force，实际为: {drive_profile}"
        )

    body_profile = LaunchConfiguration("body_profile").perform(context)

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
            ),
            # 本包自带 LinkKinematicsPublisher。显式加安装前缀，不能依赖调用终端
            # 恰好继承了某个开发环境的全局插件搜索路径。
            "IGN_GAZEBO_SYSTEM_PLUGIN_PATH": os.pathsep.join(
                filter(
                    None,
                    [
                        os.path.join(get_package_prefix("sentry_simulation"), "lib"),
                        os.environ.get("IGN_GAZEBO_SYSTEM_PLUGIN_PATH", ""),
                    ],
                )
            ),
        },
    )

    model_xml = (Path(model_path).read_text() if drive_profile == "velocity"
                 else _force_profile_model_xml(model_path, pkg_share, context.launch_configurations.get('frozen_drive')))
    profile_path = LaunchConfiguration('body_profile_file').perform(context)
    model_source = ["-string", _body_profile_model_xml(model_xml, body_profile, profile_path)]

    spawn = Node(
        package="ros_gz_sim",
        executable="create",
        output="screen",
        arguments=[
            *model_source,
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
                "config_file": context.launch_configurations.get('frozen_bridge') or os.path.join(pkg_share, "config", "ros_gz_bridge.yaml"),
                "use_sim_time": True,
            }
        ],
    )

    # Ignition 点云缺 per-point `time` 字段，Point-LIO 的 VELO16 分支需要它才能走
    # given_offset_time=true 的路径；同时要滤掉 ±inf 的无回波占位点。时间跨度显式
    # 作为 launch 参数，便于验证“伪逐点时间”不会被误当成 Gazebo 传感器真实时序。
    cloud_adapter = Node(
        package="sentry_simulation",
        executable="sim_cloud_adapter",
        name="sim_cloud_adapter",
        output="screen",
        parameters=[
            {
                "input_topic": "/livox/lidar/pointcloud_raw",
                "output_topic": "/livox/lidar/pointcloud",
                "point_time_span_s": point_time_span_s,
                "use_sim_time": True,
            }
        ],
    )

    return [gazebo, spawn, bridge, cloud_adapter]


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription(
        [
            *[DeclareLaunchArgument(name, default_value='') for name in
              ('frozen_world', 'frozen_model', 'frozen_drive', 'frozen_bridge')],
            DeclareLaunchArgument("body_profile", default_value="legacy", choices=["legacy", "nominal_520"]),
            DeclareLaunchArgument('body_profile_file', default_value=str(
                Path(get_package_share_directory('sentry_simulation')) / 'config/body_profiles.yaml')),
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
            DeclareLaunchArgument('runtime_config', default_value=str(
                Path(get_package_share_directory('sentry_simulation')) / 'config/runtime.yaml')),
            DeclareLaunchArgument("x_pose", default_value=RuntimeSetting('spawn', 'x')),
            DeclareLaunchArgument("y_pose", default_value=RuntimeSetting('spawn', 'y')),
            # 轮子半径 0.06，底盘半高 0.06，落地时 base_footprint 应在 z=0；
            # 给 5 cm 余量让物理引擎自行沉降，避免初始穿模弹跳。
            DeclareLaunchArgument("z_pose", default_value=RuntimeSetting('spawn', 'z')),
            DeclareLaunchArgument("yaw", default_value=RuntimeSetting('spawn', 'yaw')),
            DeclareLaunchArgument(
                "sim_point_time_span_s",
                default_value=RuntimeSetting('point_time_span_s'),
                description=(
                    "写入仿真 PointCloud2 的伪逐点 time 总跨度（秒）；默认 1 us，"
                    "因为 gpu_lidar 输出的是接近当前的离散快照。必须为有限正数。"
                ),
            ),
            DeclareLaunchArgument(
                "drive_profile",
                default_value="force",
                description=(
                    "force=默认限幅 P 力控，保持 IMU 与后求解刚体运动一致；"
                    "velocity=既有运动学赋速，仅保留为兼容入口和非物理输入负例。"
                ),
            ),
            DeclareLaunchArgument(
                "lidar_mount",
                default_value="legacy",
                choices=["legacy", "inverted_520"],
                description=(
                    "雷达安装 preset。legacy=老哨兵（正装 + roll -58.0645°，IMU 离地"
                    " 0.49690）；inverted_520=新哨兵当前标称（点云原点离地 520 mm，"
                    "IMU 离地 0.56412）。520 mm 由 SW 522.1 mm 与带载尺量约 519 mm"
                    "收敛；方向、水平偏置与随动关系仍待现场确认。选择 sentry_inverted"
                    "模型时必须与 robot_state_publisher 的同名参数一致。"
                ),
            ),
            OpaqueFunction(function=_launch_setup),
        ]
    )
