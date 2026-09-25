"""启动最终速度许可门（safety gate）。

位置：**cmd_vel_adapter 之后**、下游执行器之前。放在 adapter 之前的话，`/cmd_spin`
注入的 angular.z 会绕过本门 —— adapter 是 cmd_spin 的汇入点。

它订阅四路 health/status（在本节点出现之前它们全仓零订阅者），任一必需源无数据、
过期或自报不健康时输出零速。正式导航还检查地形来源并按需限制速度，不做坐标旋转。
"""
# pyright: reportMissingImports=false, reportAttributeAccessIssue=false

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    args = [
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        DeclareLaunchArgument("startup_inhibit", default_value="false",
                              description="启动保持零速，预检通过后才允许解除。"),
        DeclareLaunchArgument(
            "enabled",
            default_value="true",
            description="false 时跳过健康许可；有效性与速度上限仍生效；仍照常发布状态，"
                        "这样'门被关掉了'本身是可观测的。",
        ),
        DeclareLaunchArgument(
            "input_cmd_vel_topic",
            default_value="/cmd_vel",
            description="上游速度（cmd_vel_adapter 的输出）。",
        ),
        DeclareLaunchArgument(
            "output_cmd_vel_topic",
            default_value="/cmd_vel_safe",
            description="许可后的速度；下游执行器只应订阅这个。",
        ),
        DeclareLaunchArgument("sensor_health_topic", default_value="/sensor/mid360/health"),
        DeclareLaunchArgument("localization_status_topic", default_value="/localization/status"),
        DeclareLaunchArgument(
            "frame_status_topic", default_value="/sentry_frame_adapter/status"
        ),
        DeclareLaunchArgument("bridge_status_topic", default_value="/sentry_bridge/status"),
        DeclareLaunchArgument("terrain_topic", default_value="/terrain_map"),
        DeclareLaunchArgument("terrain_ext_topic", default_value="/terrain_map_ext"),
        DeclareLaunchArgument("terrain_frame", default_value="odom"),
        DeclareLaunchArgument("terrain_timeout_s", default_value="0.3"),
        DeclareLaunchArgument(
            "require_terrain", default_value="false",
            description="正式导航要求两路地形点云均新鲜；独立运动/串口台架可不启动地形链。",
        ),
        DeclareLaunchArgument(
            "terrain_status_topic", default_value="/terrain_map_status",
            description="terrain_analysis 的同帧配对状态（A 批新增）。",
        ),
        DeclareLaunchArgument(
            "terrain_ext_status_topic", default_value="/terrain_map_ext_status",
            description="terrain_analysis_ext 的同帧配对状态（A 批新增）。",
        ),
        DeclareLaunchArgument(
            "require_terrain_status", default_value="false",
            description="A 批严格门：terrain 状态未配对/地面失效/输出暂停时关闭许可。"
                        "启用前须完成 A2/A3 联合验收；shadow 阶段保持 false 只观察状态。",
        ),
        DeclareLaunchArgument(
            "terrain_pair_tolerance_s", default_value="0.0",
            description="兼容旧入口；严格配对始终要求完全相同的测量戳。",
        ),
        DeclareLaunchArgument("require_terrain_consumers", default_value="false"),
        DeclareLaunchArgument(
            "max_planar_speed_mps", default_value="-1.0",
            description="末级平移模长上限，-1 不附加限制，0 禁止平移。",
        ),
        DeclareLaunchArgument(
            "max_angular_speed_radps", default_value="-1.0",
            description="末级自旋绝对值上限，-1 不附加限制，0 禁止自旋。",
        ),
        DeclareLaunchArgument(
            "health_timeout_s",
            default_value="1.0",
            description="健康源的到达间隔上限。超过即视为发布者掉线 —— 崩溃的节点"
                        "不会发 healthy=false，它什么都不发。",
        ),
        DeclareLaunchArgument("cmd_vel_timeout_s", default_value="0.5"),
        DeclareLaunchArgument(
            "recovery_hold_s",
            default_value="0.5",
            description="恢复后需连续健康这么久才放行。健康信号在故障边界会抖动，"
                        "没有保持时间的门会把速度切成断续脉冲。",
        ),
        DeclareLaunchArgument("publish_rate_hz", default_value="50.0"),
        DeclareLaunchArgument("require_sensor_health", default_value="true"),
        DeclareLaunchArgument("require_localization_status", default_value="true"),
        DeclareLaunchArgument("require_frame_status", default_value="true"),
        DeclareLaunchArgument(
            "require_bridge_status",
            default_value="false",
            description="仿真链没有 sentry_bridge，默认 false；实车入口应传 true。",
        ),
    ]

    node = Node(
        package="sentry_frame_adapter",
        executable="safety_gate_node",
        name="safety_gate",
        output="screen",
        parameters=[
            {
                "use_sim_time": LaunchConfiguration("use_sim_time"),
                "enabled": LaunchConfiguration("enabled"),
                "startup_inhibit": LaunchConfiguration("startup_inhibit"),
                "health_timeout_s": LaunchConfiguration("health_timeout_s"),
                "cmd_vel_timeout_s": LaunchConfiguration("cmd_vel_timeout_s"),
                "recovery_hold_s": LaunchConfiguration("recovery_hold_s"),
                "publish_rate_hz": LaunchConfiguration("publish_rate_hz"),
                "require_sensor_health": LaunchConfiguration("require_sensor_health"),
                "require_localization_status": LaunchConfiguration(
                    "require_localization_status"
                ),
                "require_frame_status": LaunchConfiguration("require_frame_status"),
                "require_bridge_status": LaunchConfiguration("require_bridge_status"),
                "require_terrain": LaunchConfiguration("require_terrain"),
                "terrain_timeout_s": LaunchConfiguration("terrain_timeout_s"),
                "terrain_frame": LaunchConfiguration("terrain_frame"),
                "require_terrain_status": LaunchConfiguration("require_terrain_status"),
                "require_terrain_consumers": LaunchConfiguration("require_terrain_consumers"),
                "terrain_pair_tolerance_s": LaunchConfiguration("terrain_pair_tolerance_s"),
                "max_planar_speed_mps": LaunchConfiguration("max_planar_speed_mps"),
                "max_angular_speed_radps": LaunchConfiguration("max_angular_speed_radps"),
            }
        ],
        remappings=[
            ("cmd_vel_in", LaunchConfiguration("input_cmd_vel_topic")),
            ("cmd_vel_out", LaunchConfiguration("output_cmd_vel_topic")),
            ("sensor_health", LaunchConfiguration("sensor_health_topic")),
            ("localization_status", LaunchConfiguration("localization_status_topic")),
            ("frame_status", LaunchConfiguration("frame_status_topic")),
            ("bridge_status", LaunchConfiguration("bridge_status_topic")),
            ("terrain_map", LaunchConfiguration("terrain_topic")),
            ("terrain_map_ext", LaunchConfiguration("terrain_ext_topic")),
            ("terrain_map_status", LaunchConfiguration("terrain_status_topic")),
            ("terrain_map_ext_status", LaunchConfiguration("terrain_ext_status_topic")),
        ],
    )

    return LaunchDescription([*args, node])
