"""S2.5 V1 competition.launch.py：mid360 单链全栈编排。

启动序列（默认）：
1. RSP（sentry_description）—— URDF TF
2. sentry_frame_adapter.cmd_vel_adapter —— fake_yaw_base 速度旋转到 big_yaw_link
3. sentry_frame_adapter.safety_gate —— 最终速度许可（消费四路 health/status）
4. livox_ros_driver2 —— Mid360 驱动（slam=False 默认开；slam=True 也要点云源）
5. sentry_sensor_pipeline.mid360_pipeline —— 规范化 + 健康监控
6. sentry_localization.localization —— Point-LIO + pose_adapter + map→odom owner（仅 slam=false）
7. sisyphus_nav.sisyphus_bringup —— Nav2 lifecycle（仅 slam=false，内部 localization/odom_bridge/RSP 禁用）
8. sentry_bridge —— 比赛串口（默认 mock）

速度链：Nav2 → /cmd_vel_nav2_result → cmd_vel_adapter → **/cmd_vel_gated**
        → safety_gate → /cmd_vel（= cmd_vel_output_topic）→ sentry_bridge

⚠ safety_gate 默认 `gate_require_bridge:=true`。sentry_bridge 自 2026-08-29 起有真串口
实现（包内 `sentry_bridge/PROTOCOL.md` wire v3），但它默认跑 mock 模式；只有
`use_serial:=true mock_serial:=false` 且端口能打开、上行帧新鲜、协议版本匹配时才报
online=true。**任一条不满足这道门就会拒绝放行速度** —— 这是有意的 fail-closed：宁可不动，
也不在"下发链路没接通"时假装能动。降级原因可从 `BridgeStatus.diagnostic` 直接读出。

slam=true 时启用 Point-LIO 纯里程计坐标下的 slam_toolbox 二维栅格建图，不启动 Nav2 控制链。
S2 阶段决策默认关闭（start_legacy_decision=false），仅占位。
"""
# pyright: reportMissingImports=false, reportAttributeAccessIssue=false

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    GroupAction,
    IncludeLaunchDescription,
    LogInfo,
    OpaqueFunction,
)
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def _validate_terrain_contract(context):
    mode = LaunchConfiguration("terrain_validity_mode").perform(context)
    obstacle_mode = LaunchConfiguration("obstacle_cloud_mode").perform(context)
    support_mode = LaunchConfiguration("obstacle_support_mode").perform(context)
    if mode not in ("legacy", "strict"):
        raise RuntimeError("terrain_validity_mode 必须是 legacy 或 strict")
    if obstacle_mode not in ("legacy", "shadow", "filtered"):
        raise RuntimeError("obstacle_cloud_mode 必须是 legacy、shadow 或 filtered")
    if support_mode not in ("off", "representative", "spatial", "temporal"):
        raise RuntimeError("obstacle_support_mode 非法")
    if obstacle_mode == "filtered" and support_mode == "off":
        raise RuntimeError("obstacle_cloud_mode=filtered 要求 obstacle_support_mode 非 off")
    if mode == "strict":
        for key in ("enable_safety_gate", "start_terrain_obstacles"):
            if LaunchConfiguration(key).perform(context).lower() not in ("true", "1"):
                raise RuntimeError("terrain_validity_mode=strict 要求 " + key + "=true")
    return [LogInfo(msg="terrain_validity_mode=" + mode)]


def generate_launch_description() -> LaunchDescription:
    args = [
        # 默认必须指向 sentry_localization/maps/<mode>/ 下真实存在的地图 stem。
        # 旧默认 "corridor" 在仓内没有对应 yaml/pgm，use_static_map 默认 true 时
        # map_server 会拿不到地图而无法 activate，整个 Nav2 lifecycle 卡住。
        DeclareLaunchArgument("world", default_value="full_test_20260719"),
        DeclareLaunchArgument("mode", default_value="reality"),
        DeclareLaunchArgument("slam", default_value="false"),
        DeclareLaunchArgument(
            "use_static_map",
            default_value="true",
            description="Navigation mode: load world.yaml into Nav2 static layer without starting AMCL.",
        ),
        DeclareLaunchArgument("use_serial", default_value="false"),
        DeclareLaunchArgument("mock_serial", default_value="true"),
        DeclareLaunchArgument("startup_inhibit", default_value="false",
                              description="新车入口预检期间保持末级零速；解除后仍执行全部安全条件。"),
        DeclareLaunchArgument("device_name", default_value="/dev/gimbal"),
        DeclareLaunchArgument("baudrate", default_value="115200"),
        DeclareLaunchArgument("status_rate_hz", default_value="20.0"),
        DeclareLaunchArgument("gimbal_rate_hz", default_value="100.0"),
        DeclareLaunchArgument("chassis_tx_rate_hz", default_value="50.0"),
        DeclareLaunchArgument("gimbal_tx_rate_hz", default_value="100.0"),
        DeclareLaunchArgument("decision_tx_rate_hz", default_value="20.0"),
        DeclareLaunchArgument("cmd_vel_timeout_s", default_value="0.2"),
        DeclareLaunchArgument("gimbal_cmd_timeout_s", default_value="0.2"),
        DeclareLaunchArgument("decision_timeout_s", default_value="0.5"),
        DeclareLaunchArgument("uplink_timeout_s", default_value="0.5"),
        DeclareLaunchArgument(
            "shoot_state_timeout_s",
            default_value="0.5",
            description="B2 弹速/发射状态缓存的新鲜度预算；过期只影响自瞄诊断，不影响导航链",
        ),
        DeclareLaunchArgument("decision_default_permit", default_value="false"),
        DeclareLaunchArgument("publish_gimbal_frame_feedback", default_value="true"),
        DeclareLaunchArgument(
            "start_bridge",
            default_value="true",
            description=(
                "是否启动正式 sentry_bridge；仅当隔离的旧协议桥独占串口时关闭。"
            ),
        ),
        DeclareLaunchArgument(
            "cmd_vel_output_topic",
            default_value="/cmd_vel",
            description=(
                "big_yaw_link 速度输出（safety_gate 的输出，sentry_bridge 订阅这个）；"
                "旧协议验证时重映射到 /validation。"
            ),
        ),
        DeclareLaunchArgument(
            "enable_safety_gate",
            default_value="true",
            description=(
                "false 时 safety_gate 跳过健康许可，仅用于对照实验；命令有效性和速度上限仍生效。"
                "节点仍启动并发布 /safety_gate/status，所以'门被关掉了'本身可观测。"
            ),
        ),
        DeclareLaunchArgument(
            "gate_require_bridge",
            default_value="true",
            description=(
                "实车默认 true：sentry_bridge 的 BridgeStatus 必须参与速度许可。"
                "⚠ bridge 默认跑 mock 模式（不开串口）；真串口需 use_serial:=true "
                "mock_serial:=false。真串口下 online 要求端口已开 + 上行帧新鲜 + 协议版本匹配，"
                "任一不满足门就**拒绝放行** —— 这是正确的 fail-closed，"
                "降级原因见 BridgeStatus.diagnostic。"
            ),
        ),
        DeclareLaunchArgument(
            "gate_require_terrain_status",
            default_value="false",
            description=(
                "A 批（近身伪点云计划）严格地形门：terrain_map_status / "
                "terrain_map_ext_status 未配对、地面失效或输出暂停时关闭速度许可。"
                "默认 false（shadow）：状态仅观察，不改变门行为；启用前须完成 "
                "A2 消费端有效期与 A3 联合验收。"
            ),
        ),
        DeclareLaunchArgument("terrain_validity_mode", default_value="legacy",
                              description="strict 原子启用地面、消费有效期与最终许可门。"),
        DeclareLaunchArgument(
            "obstacle_cloud_mode", default_value="legacy",
            choices=["legacy", "shadow", "filtered"],
            description="Independent obstacle cloud input mode; legacy is the default.",
        ),
        DeclareLaunchArgument(
            "obstacle_support_mode", default_value="off",
            choices=["off", "representative", "spatial", "temporal"],
            description="C1/C2/C3 support policy; off is the default.",
        ),
        DeclareLaunchArgument(
            "legacy_nav_validation",
            default_value="false",
            description="首轮低速验证：XY 到点，末级平移模长不超过 0.35 m/s，禁止独立自旋。",
        ),
        DeclareLaunchArgument("use_odin", default_value="false"),
        DeclareLaunchArgument("start_livox_driver", default_value="true",
                              description="启动实体 Livox 驱动；仅离线回放/隔离 smoke 关闭，传感器校验仍保留。"),
        DeclareLaunchArgument("use_rviz", default_value="false"),
        DeclareLaunchArgument(
            "localization_mode",
            default_value="lio_only",
            description="relocalization: small_gicp + PCD; lio_only: identity map->odom without PCD.",
        ),
        DeclareLaunchArgument("start_terrain_obstacles", default_value="true"),
        DeclareLaunchArgument(
            "mid360_tag_filter", default_value="strict",
            choices=["legacy", "reject_adhesion", "strict"],
            description="MID360 quality gate: strict keeps only tag low 6 bits zero; legacy restores the old rule.",
        ),
        DeclareLaunchArgument(
            "mid360_self_filter", default_value="configured",
            choices=["configured", "off", "chassis_520"],
            description="MID360 self filter: configured follows YAML; off disables; chassis_520 requires inverted_520.",
        ),
        DeclareLaunchArgument(
            "robot_radius", default_value="",
            description="导航时同时覆盖两个 costmap 的整车圆形包络（米）；应由实测旋转包络加余量确定。",
        ),
        DeclareLaunchArgument(
            "nav2_params_file",
            default_value="",
            description="Optional Nav2 params override. Empty lets sisyphus_bringup select its default/profile params.",
        ),
        DeclareLaunchArgument("start_legacy_decision", default_value="false"),
        DeclareLaunchArgument(
            "livox_topic", default_value="/livox/lidar/pointcloud",
            description="Livox PointCloud2 side output used by sensor health/normalization.",
        ),
        DeclareLaunchArgument(
            "lidar_mount",
            default_value="legacy",
            choices=["legacy", "inverted_520"],
            description=(
                "Mid360 安装 preset，透传给 robot_state_publisher 的 URDF。"
                "legacy=老哨兵（正装 + roll -58.0645°）；inverted_520=新哨兵当前"
                "倒置标称（点云原点离地 520 mm，SW 522.1 mm、带载尺量约 519 mm）。"
                "方向、水平偏置与随动关系仍须现场确认；确认前只允许低风险传感器/定位"
                "验证，不得据此宣称实车导航几何已经标定。"
            ),
        ),
    ]

    slam = LaunchConfiguration("slam")
    use_rviz = LaunchConfiguration("use_rviz")
    map_yaml = PathJoinSubstitution([
        FindPackageShare("sentry_localization"),
        "maps",
        LaunchConfiguration("mode"),
        PythonExpression(["'", LaunchConfiguration("world"), ".yaml'"]),
    ])

    rsp_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution(
                [FindPackageShare("sentry_description"), "launch", "robot_state_publisher.launch.py"]
            )
        ),
        launch_arguments={
            # 雷达安装 preset 必须与实车/仿真模型一致（几何契约，
            # test_sim_geometry_matches_urdf 锁同一张表）。
            "lidar_mount": LaunchConfiguration("lidar_mount"),
        }.items(),
    )

    # ⚠ adapter 的输出不再直连 sentry_bridge，而是先过 safety_gate。
    # 中间话题固定为 /cmd_vel_gated —— 它是内部接线，不对外暴露为参数，
    # 免得有人把它配成 = cmd_vel_output_topic 从而让门自己短路。
    cmd_vel_adapter = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution(
                [FindPackageShare("sentry_frame_adapter"), "launch", "cmd_vel_adapter.launch.py"]
            )
        ),
        launch_arguments={
            "output_cmd_vel_topic": "/cmd_vel_gated",
        }.items(),
        condition=UnlessCondition(slam),
    )

    # 最终速度许可门。四路 health/status 的唯一消费者。
    #
    # 位置必须在 cmd_vel_adapter **之后**：adapter 是 /cmd_spin 的汇入点，门放在它之前
    # 的话，自旋注入的 angular.z 会绕过门。红线 4 不受影响 —— 本节点只做零/透传，
    # 不做任何坐标旋转。
    #
    # 与仿真的差异之一是 require_bridge_status:=true：实车有 sentry_bridge，它的
    # BridgeStatus 必须参与许可。默认 bridge 是 mock（不开串口），因此默认配置下门会拒绝
    # 放行；真实模式还要求端口已开、上行帧新鲜且协议版本匹配。这是正确的 fail-closed 行为。
    # 真实串口联调前不要用关闭 require_bridge_status 的方式冒充互操作证据。
    safety_gate = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution(
                [FindPackageShare("sentry_frame_adapter"), "launch", "safety_gate.launch.py"]
            )
        ),
        launch_arguments={
            "enabled": LaunchConfiguration("enable_safety_gate"),
            "startup_inhibit": LaunchConfiguration("startup_inhibit"),
            "input_cmd_vel_topic": "/cmd_vel_gated",
            "output_cmd_vel_topic": LaunchConfiguration("cmd_vel_output_topic"),
            "require_bridge_status": LaunchConfiguration("gate_require_bridge"),
            # 关闭 terrain 启动不能让正式入口继续无感知行驶。
            "require_terrain": "true",
            # A 批严格地形门：默认 shadow（false），验收后启用。
            "require_terrain_status": PythonExpression([
                "'", LaunchConfiguration("terrain_validity_mode"), "' == 'strict' or '",
                LaunchConfiguration("gate_require_terrain_status"), "'.lower() == 'true'",
            ]),
            "require_terrain_consumers": PythonExpression([
                "'", LaunchConfiguration("terrain_validity_mode"), "' == 'strict'",
            ]),
            # 首轮舵轮低速检查：所有上游平移按模长限制，独立自旋也受末级门约束。
            "max_planar_speed_mps": PythonExpression([
                "0.35 if '", LaunchConfiguration("legacy_nav_validation"),
                "'.lower() in ('true', '1') else -1.0",
            ]),
            "max_angular_speed_radps": PythonExpression([
                "0.0 if '", LaunchConfiguration("legacy_nav_validation"),
                "'.lower() in ('true', '1') else -1.0",
            ]),
        }.items(),
        condition=UnlessCondition(slam),
    )

    sensor_pipeline = GroupAction(
        scoped=True,
        actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    PathJoinSubstitution(
                        [
                            FindPackageShare("sentry_sensor_pipeline"),
                            "launch",
                            "mid360_pipeline.launch.py",
                        ]
                    )
                ),
                launch_arguments={
                    "input_cloud_topic": LaunchConfiguration("livox_topic"),
                }.items(),
            ),
        ],
    )

    livox_driver = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution(
                [FindPackageShare("sentry_sensor_pipeline"), "launch", "livox_driver.launch.py"]
            )
        ),
        condition=IfCondition(LaunchConfiguration("start_livox_driver")),
    )

    localization_group = GroupAction(
        condition=UnlessCondition(slam),
        actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    PathJoinSubstitution(
                        [FindPackageShare("sentry_localization"), "launch", "localization.launch.py"]
                    )
                ),
                launch_arguments={
                    "world": LaunchConfiguration("world"),
                    "mode": LaunchConfiguration("mode"),
                    "localization_mode": LaunchConfiguration("localization_mode"),
                    "mid360_tag_filter": LaunchConfiguration("mid360_tag_filter"),
                    "mid360_self_filter": LaunchConfiguration("mid360_self_filter"),
                    "lidar_mount": LaunchConfiguration("lidar_mount"),
                    "obstacle_cloud_enabled": PythonExpression([
                        "'", LaunchConfiguration("obstacle_cloud_mode"), "' != 'legacy'",
                    ]),
                }.items(),
            ),
        ],
    )

    nav2_group = GroupAction(
        condition=UnlessCondition(slam),
        actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    PathJoinSubstitution(
                        [FindPackageShare("sisyphus_nav"), "launch", "sisyphus_bringup.launch.py"]
                    )
                ),
                launch_arguments={
                    "use_rviz": use_rviz,
                    "params_file": LaunchConfiguration("nav2_params_file"),
                    "terrain_validity_mode": LaunchConfiguration("terrain_validity_mode"),
                    "obstacle_cloud_mode": LaunchConfiguration("obstacle_cloud_mode"),
                    "obstacle_support_mode": LaunchConfiguration("obstacle_support_mode"),
                    "start_terrain_obstacles": LaunchConfiguration("start_terrain_obstacles"),
                    "robot_radius": LaunchConfiguration("robot_radius"),
                    "start_localization": "false",
                    "start_map_server": LaunchConfiguration("use_static_map"),
                    "map": map_yaml,
                    "start_odom_bridge": "false",
                    "start_robot_state_publisher": "false",
                    "legacy_nav_validation": LaunchConfiguration(
                        "legacy_nav_validation"
                    ),
                }.items(),
            ),
        ],
    )

    bridge_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution(
                [FindPackageShare("sentry_bridge"), "launch", "sentry_bridge.launch.py"]
            )
        ),
        launch_arguments={
            "use_serial": LaunchConfiguration("use_serial"),
            "mock_serial": LaunchConfiguration("mock_serial"),
            "device_name": LaunchConfiguration("device_name"),
            "baudrate": LaunchConfiguration("baudrate"),
            "status_rate_hz": LaunchConfiguration("status_rate_hz"),
            "gimbal_rate_hz": LaunchConfiguration("gimbal_rate_hz"),
            "chassis_tx_rate_hz": LaunchConfiguration("chassis_tx_rate_hz"),
            "gimbal_tx_rate_hz": LaunchConfiguration("gimbal_tx_rate_hz"),
            "decision_tx_rate_hz": LaunchConfiguration("decision_tx_rate_hz"),
            "cmd_vel_timeout_s": LaunchConfiguration("cmd_vel_timeout_s"),
            "gimbal_cmd_timeout_s": LaunchConfiguration("gimbal_cmd_timeout_s"),
            "decision_timeout_s": LaunchConfiguration("decision_timeout_s"),
            "uplink_timeout_s": LaunchConfiguration("uplink_timeout_s"),
            "shoot_state_timeout_s": LaunchConfiguration("shoot_state_timeout_s"),
            "decision_default_permit": LaunchConfiguration("decision_default_permit"),
            "publish_gimbal_frame_feedback": LaunchConfiguration(
                "publish_gimbal_frame_feedback"
            ),
        }.items(),
        condition=IfCondition(LaunchConfiguration("start_bridge")),
    )

    bridge_group = GroupAction(
        condition=UnlessCondition(slam),
        actions=[bridge_launch],
    )

    # legacy sentry_decision 发布 example_interfaces/Float32 的 cmd_spin，而本仓契约
    # （NAVIGATION_INTERFACE §3.2）要求 std_msgs/Float64，且状态机只在状态切换时发一次，
    # 远低于 cmd_vel_adapter 的 spin_timeout。这里把它 remap 到 cmd_spin_legacy，
    # 由 cmd_spin_bridge 完成类型转换 + 定频重发，上游 symlink 包保持只读。
    legacy_decision = Node(
        package="sentry_decision",
        executable="sentry_decision_node",
        name="sentry_decision",
        output="screen",
        remappings=[("cmd_spin", "cmd_spin_legacy")],
        condition=IfCondition(LaunchConfiguration("start_legacy_decision")),
    )

    legacy_cmd_spin_bridge = Node(
        package="sentry_frame_adapter",
        executable="cmd_spin_bridge_node",
        name="cmd_spin_bridge",
        output="screen",
        parameters=[
            {
                "input_topic": "cmd_spin_legacy",
                "output_topic": "cmd_spin",
                "input_timeout_s": 1.0,
                "publish_rate_hz": 20.0,
            }
        ],
        condition=IfCondition(LaunchConfiguration("start_legacy_decision")),
    )

    mapping_group = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution(
                [FindPackageShare("sentry_bringup"), "launch", "mapping.launch.py"]
            )
        ),
        condition=IfCondition(slam),
        launch_arguments={
            "mapping_projection": PythonExpression([
                "'expiring' if '", LaunchConfiguration("terrain_validity_mode"),
                "' == 'strict' else 'legacy'",
            ]),
            "mapping_strict_validity": PythonExpression([
                "'", LaunchConfiguration("terrain_validity_mode"), "' == 'strict'",
            ]),
            "use_rviz": use_rviz,
            "mid360_tag_filter": LaunchConfiguration("mid360_tag_filter"),
            "mid360_self_filter": LaunchConfiguration("mid360_self_filter"),
            "lidar_mount": LaunchConfiguration("lidar_mount"),
            "obstacle_cloud_mode": LaunchConfiguration("obstacle_cloud_mode"),
            "obstacle_support_mode": LaunchConfiguration("obstacle_support_mode"),
        }.items(),
    )

    return LaunchDescription(
        [
            *args,
            OpaqueFunction(function=_validate_terrain_contract),
            LogInfo(msg="use_odin 为兼容参数，不会启动副链；请显式使用 sentry_odin_overlay。",
                    condition=IfCondition(LaunchConfiguration("use_odin"))),
            rsp_launch,
            cmd_vel_adapter,
            safety_gate,
            livox_driver,
            sensor_pipeline,
            localization_group,
            nav2_group,
            bridge_group,
            legacy_decision,
            legacy_cmd_spin_bridge,
            mapping_group,
        ]
    )
