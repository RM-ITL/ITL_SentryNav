"""在操作手笔记本上启动 RViz，连接 NUC 上已经运行的导航图。

这个入口只启动本地 RViz，不启动、停止或托管 NUC 上的任何导航节点。
NUC 与笔记本必须使用相同的 ROS_DOMAIN_ID 和 RMW_IMPLEMENTATION。
"""
# pyright: reportMissingImports=false

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import EnvironmentVariable, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description() -> LaunchDescription:
    use_local_rviz = LaunchConfiguration("use_local_rviz")
    rviz_config = LaunchConfiguration("rviz_config")
    use_sim_time = LaunchConfiguration("use_sim_time")
    ros_domain_id = LaunchConfiguration("ros_domain_id")
    rmw_implementation = LaunchConfiguration("rmw_implementation")

    rviz_node = Node(
        package="rviz2",
        executable="rviz2",
        name="sentry_local_rviz",
        output="screen",
        arguments=["-d", rviz_config],
        parameters=[{"use_sim_time": use_sim_time}],
        additional_env={
            "ROS_DOMAIN_ID": ros_domain_id,
            "ROS_LOCALHOST_ONLY": "0",
            "RMW_IMPLEMENTATION": rmw_implementation,
        },
        condition=IfCondition(use_local_rviz),
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "use_local_rviz",
                default_value="true",
                description="是否在当前（操作手）电脑启动 RViz。",
            ),
            DeclareLaunchArgument(
                "rviz_config",
                default_value=PathJoinSubstitution(
                    [FindPackageShare("sisyphus_nav"), "rviz", "remote_navigation.rviz"]
                ),
                description="本地远程导航 RViz 配置文件。",
            ),
            DeclareLaunchArgument(
                "use_sim_time",
                default_value="false",
                description="真车必须为 false。",
            ),
            DeclareLaunchArgument(
                "ros_domain_id",
                default_value=EnvironmentVariable("ROS_DOMAIN_ID", default_value="0"),
                description="必须与 NUC 导航进程的 ROS_DOMAIN_ID 一致。",
            ),
            DeclareLaunchArgument(
                "rmw_implementation",
                default_value=EnvironmentVariable(
                    "RMW_IMPLEMENTATION", default_value="rmw_fastrtps_cpp"
                ),
                description="必须与 NUC 导航进程使用兼容的 DDS 实现。",
            ),
            rviz_node,
        ]
    )
