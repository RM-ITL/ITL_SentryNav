# pyright: reportMissingImports=false, reportAttributeAccessIssue=false

"""一条命令起完整仿真导航链。

组成（顺序即依赖顺序）：
  1. sentry_simulation.gazebo         —— Ignition + spawn + 桥接 + 点云适配
  2. sentry_sensor_pipeline           —— IMU frame 规范化（与实车同一条代码路径）
  3. sentry_localization.localization —— Point-LIO + pose_adapter（仿真专用 point_lio 配置）
  4. sisyphus_nav.sisyphus_bringup    —— terrain 障碍链 + Nav2

刻意复用实车 launch 而不为仿真另写一套：仿真的价值全在于"跑的是实车那条链"。
仿真专属件是 gazebo.launch.py 与 point_lio_mid360_simulation.yaml。后者把输入接口改成
PointCloud2（VELO16 分支：没有 MID360 tag 字段，tag 筛选不适用），并按仿真 IMU 物理量
改了 satu_acc/acc_norm 等单位相关项，不是"只改接口"。自车过滤与实车同一套圆柱判定，
由 mid360_self_filter 透传给 localization。

    ros2 launch sentry_simulation simulation_bringup.launch.py
    ros2 launch sentry_simulation simulation_bringup.launch.py headless:=false use_rviz:=true
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    GroupAction,
    IncludeLaunchDescription,
    TimerAction,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from sentry_config import ConfigRepository
from sentry_config.launch import ValidationLimit
from sentry_config.layout import simulation_runtime


def generate_launch_description() -> LaunchDescription:
    pkg_share = get_package_share_directory("sentry_simulation")
    settings = simulation_runtime(os.path.join(pkg_share, 'config', 'runtime.yaml'))
    tuning = ConfigRepository()
    standalone = tuning.resolve("standalone_frame")

    world = LaunchConfiguration("world")
    headless = LaunchConfiguration("headless")
    drive_profile = LaunchConfiguration("drive_profile")
    lidar_mount = LaunchConfiguration("lidar_mount")
    point_time_span_s = LaunchConfiguration("sim_point_time_span_s")
    use_rviz = LaunchConfiguration("use_rviz")

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(pkg_share, "launch", "gazebo.launch.py")),
        launch_arguments={
            "world": world,
            "body_profile": LaunchConfiguration("body_profile"),
            "headless": headless,
            "drive_profile": drive_profile,
            "lidar_mount": lidar_mount,
            "sim_point_time_span_s": point_time_span_s,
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
            # 显式透传，不依赖 include 作用域泄漏：chassis_520/chassis_520_near 的
            # 安装校验与圆柱参数都在 localization.launch.py 里，与实车同一实现。
            "lidar_mount": lidar_mount,
            "mid360_self_filter": LaunchConfiguration("mid360_self_filter"),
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
    # 只把输出话题重映射到 /cmd_vel_sim。实车上这里接的是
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
            "cmd_vel_timeout_s": LaunchConfiguration("command_timeout_s"),
        }.items(),
    )

    # 最终速度许可门。它是四路 health/status 在本仓的第一个订阅者——在它出现之前，
    # 那四路话题全仓零订阅，健康信号不参与任何速度决策（实证危害：localization.launch.py
    # 缺 use_sim_time 导致 /localization/status 恒 degraded，长期无人发现）。
    #
    # 位置必须在 cmd_vel_adapter **之后**：adapter 是 /cmd_spin 的汇入点，门放在它之前
    # 的话 angular.z 会绕过门。红线 4 不受影响——本节点只做零/透传，不做坐标旋转。
    #
    # require_bridge_status 保持默认 false：仿真链没有 sentry_bridge，要求它会让门永久拒绝。
    safety_gate = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution(
                [
                    FindPackageShare("sentry_frame_adapter"),
                    "launch",
                    "safety_gate.launch.py",
                ]
            )
        ),
        launch_arguments={
            "use_sim_time": "true",
            "enabled": LaunchConfiguration("enable_safety_gate"),
            "startup_inhibit": LaunchConfiguration("startup_inhibit"),
            "cmd_vel_timeout_s": LaunchConfiguration("command_timeout_s"),
            "input_cmd_vel_topic": "/cmd_vel_sim",
            "output_cmd_vel_topic": "/cmd_vel_safe_sim",
            # 见下方 DeclareLaunchArgument 的说明：这是隔离实验用的注入点。
            "require_bridge_status": LaunchConfiguration("gate_require_bridge"),
            "require_terrain": "true",
            "max_planar_speed_mps": ValidationLimit("execution.gate.max_planar_speed_mps", tuning),
            "max_angular_speed_radps": ValidationLimit("execution.gate.max_angular_speed_radps", tuning),
        }.items(),
    )

    # 速度链的第二级旋转，模拟实车电控：读云台关节真值，把许可后的 big_yaw_link 系速度
    # 转成 chassis 系，交给 Gazebo 的 VelocityControl。
    #
    # 它是**已知正确的参考实现**，作用是让上游 cmd_vel_adapter 的第一级旋转能被端到端
    # 检验：两级串起来 v_C = R(φ)·R(θ)ᵀ·v_F，θ=φ 时车的世界系运动方向应与云台角无关。
    # 详见 sentry_simulation/sim_chassis_executor.py 的模块注释。
    #
    # ⚠ input_topic 必须是 safety gate 的输出而不是 adapter 的输出，否则门形同虚设
    # （速度绕过它直达执行器）。test_sim_launch_contract 锁住了这一点。
    chassis_executor = Node(
        package="sentry_simulation",
        executable="sim_chassis_executor",
        name="sim_chassis_executor",
        output="screen",
        parameters=[
            PathJoinSubstitution([FindPackageShare('sentry_simulation'), 'config', 'executor.yaml']),
            {
                "use_sim_time": True,
                "input_topic": LaunchConfiguration("executor_input_topic"),
                "input_timeout_s": LaunchConfiguration("command_timeout_s"),
                "output_topic": "/cmd_vel_chassis_sim",
                "joint_states_topic": "/sim/joint_states",
                "gimbal_joint_name": "chassis_to_big_yaw",
            }
        ],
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
        launch_arguments={
            "use_sim_time": "true",
            # 雷达安装 preset 必须与 gazebo.launch.py 的同名参数一致：SDF 模型与
            # URDF 是同一几何契约的两份表述，一边 legacy 一边 inverted 时
            # test_sim_geometry_matches_urdf 锁住的对应关系在运行时被打破。
            "lidar_mount": lidar_mount,
        }.items(),
    )

    navigation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution(
                [FindPackageShare("sisyphus_nav"), "launch", "sisyphus_bringup.launch.py"]
            )
        ),
        condition=IfCondition(LaunchConfiguration("start_navigation")),
        launch_arguments={
            "use_sim_time": "true",
            "start_terrain_obstacles": "true",
            "start_map_server": LaunchConfiguration("start_map_server"),
            "map": LaunchConfiguration("map"),
            "lidar_mount": lidar_mount,
            # 定位由上面的 localization 独占，避免两处都起 Point-LIO。
            "start_localization": "false",
            # ⚠ 必须显式关掉（默认 true）。odom_bridge 是 pre-S2.5 legacy 路径，
            # 它也发布 odom -> fake_yaw_base，与 pose_adapter 构成**双 TF owner**，
            # 直接违反红线 3。实车入口 competition.launch.py 一直传 false，
            # 而本文件此前漏了这一项（2026-08-05 修）。
            # 症状极具误导性：TF 读到的 roll 在 0 和 -58.06°（雷达安装角）之间随
            # 采样时刻跳变，看起来像 Point-LIO 重力对齐失败或 IMU 单位错——
            # 实际是两条 TF 在同一条边上交替被读到。verify_nav_loop 表现为
            # 路程 178 m 而净位移仅 3.9 m（车按错误姿态解释速度、来回乱走）。
            "start_odom_bridge": "false",
            # RSP 已在本文件最先启动，这里不能再起一份（两个 RSP 会重复发同一批静态 TF）。
            "start_robot_state_publisher": "false",
            "use_rviz": use_rviz,
            "legacy_nav_validation": LaunchConfiguration("legacy_nav_validation"),
            "robot_radius": LaunchConfiguration("robot_radius"),
            # 必须显式传：sisyphus_bringup 在 rviz_config 为空时会去找
            # nav2_bringup/rviz/nav2_default_view.rviz，而本机并未安装 nav2_bringup，
            # 于是它 fallback 成空字符串、RViz 以无配置启动——开出来是一个只有 Grid 的
            # 空白窗口，看不到 TF、机器人、costmap 和路径。指向本仓自己的配置。
            "rviz_config": LaunchConfiguration("rviz_config"),
        }.items(),
    )

    # Preserve independent module defaults; an adapter rate change must not retune the gate.
    cmd_vel_adapter = GroupAction(scoped=True, actions=[cmd_vel_adapter])
    safety_gate = GroupAction(scoped=True, actions=[safety_gate])

    return LaunchDescription(
        [
            DeclareLaunchArgument("body_profile", default_value="legacy", choices=["legacy", "nominal_520"]),
            DeclareLaunchArgument("command_timeout_s", default_value=standalone.text("execution.command_timeout_s")),
            DeclareLaunchArgument("startup_inhibit", default_value="false"),
            DeclareLaunchArgument("executor_input_topic", default_value="/cmd_vel_safe_sim"),
            DeclareLaunchArgument("start_navigation", default_value="true"),
            DeclareLaunchArgument("start_map_server", default_value="false"),
            DeclareLaunchArgument("map", default_value=""),
            DeclareLaunchArgument("world", default_value="height_gate_test"),
            DeclareLaunchArgument("headless", default_value="true"),
            DeclareLaunchArgument("drive_profile", default_value="force"),
            DeclareLaunchArgument(
                "lidar_mount",
                default_value="legacy",
                choices=["legacy", "inverted_520"],
                description=(
                    "雷达安装 preset，同时传给 gazebo（选 SDF 模型）与"
                    " robot_state_publisher（选 URDF preset），保证几何契约一致。"
                    " legacy=老哨兵；inverted_520=新哨兵当前倒置标称（点云原点离地"
                    " 520 mm、IMU 离地 0.56412）。高度有 SW 与带载尺量依据；方向、"
                    "水平偏置与随动关系仍待现场确认。"
                ),
            ),
            DeclareLaunchArgument(
                "mid360_self_filter",
                default_value="configured",
                choices=["configured", "off", "chassis_520", "chassis_520_near"],
                description=(
                    "透传给 localization 的 Point-LIO 自车过滤预设；configured 跟随仿真 YAML"
                    "（默认关闭）。chassis_520/chassis_520_near 只允许 lidar_mount:=inverted_520。"
                ),
            ),
            DeclareLaunchArgument("sim_point_time_span_s", default_value=settings['point_time_span_s']),
            DeclareLaunchArgument("use_rviz", default_value="false"),
            DeclareLaunchArgument(
                "legacy_nav_validation", default_value="false",
                description="使用首轮低速控制器配置，并将末级平移模长限制为 0.35 m/s、自旋为 0。",
            ),
            DeclareLaunchArgument(
                "robot_radius", default_value="",
                description="同时覆盖两套 costmap 的软件圆形包络半径；仿真输入不代表实测尺寸。",
            ),
            DeclareLaunchArgument(
                "enable_safety_gate",
                default_value="true",
                description=(
                    "false 时 safety gate 无条件透传，用于做门是否真在拦的对照实验。"
                    "节点仍然启动并发布状态，所以'门被关掉了'本身可观测。"
                ),
            ),
            DeclareLaunchArgument(
                "gate_require_bridge",
                default_value="false",
                description=(
                    "仿真没有 sentry_bridge，默认 false（要求它会让门永久拒绝）。"
                    "置 true 是**隔离实验注入点**：它让门因缺 bridge 而拒绝，同时"
                    "定位链完好、TF 正常、cmd_vel_adapter 照常输出非零速度——这样"
                    "'车停住'只能归因于门本身。"
                    "对比杀 pose_adapter 的做法：那会同时打断 TF，adapter 自己就归零了，"
                    "分不清是门拦住的还是 adapter 拦住的。"
                ),
            ),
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
            TimerAction(period=settings['launch_delays']['description'], actions=[robot_state_publisher]),
            # 传感器与定位要等 Gazebo 起好 /clock：use_sim_time 的节点在拿到第一个
            # /clock 之前时间恒为 0，此时启动的 TF 全部落在"过去"，容差判定会失败。
            TimerAction(period=settings['launch_delays']['sensor'], actions=[sensor_pipeline]),
            TimerAction(period=settings['launch_delays']['localization'], actions=[localization]),
            # cmd_vel_adapter 要等 pose_adapter 发出 fake_yaw_base->big_yaw_link，
            # 否则它会在 TF 不可用时持续输出零速并刷 tf_unavailable 诊断。
            # sim_chassis_executor 与它同档启动：它订阅 adapter 的输出，且只依赖
            # /sim/joint_states（Gazebo 起来就有），不需要更晚。
            TimerAction(period=settings['launch_delays']['execution'], actions=[cmd_vel_adapter, safety_gate, chassis_executor]),
            # Nav2 lifecycle 要等 Point-LIO 出第一帧 odom，否则 costmap 激活时查不到 TF。
            TimerAction(period=settings['launch_delays']['navigation'], actions=[navigation]),
        ]
    )
