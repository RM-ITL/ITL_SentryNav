import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, TextSubstitution
from launch_ros.actions import Node


def generate_launch_description():
    pkg_dir = get_package_share_directory("sentry_decision")

    # mode 参数决定加载哪套配置目录
    mode = LaunchConfiguration("mode")
    decision_source_mode = LaunchConfiguration("decision_source_mode")

    declare_mode_cmd = DeclareLaunchArgument(
        "mode",
        default_value="corridor",
        description="决策参数目录: corridor / rmul / rmuc_red / rmuc_blue / bingguan2",
    )

    declare_decision_source_mode_cmd = DeclareLaunchArgument(
        "decision_source_mode",
        default_value="standalone",
        description="决策真源模式: referee / standalone",
    )

    declare_params_file_cmd = DeclareLaunchArgument(
        "params_file",
        default_value=[
            TextSubstitution(text=os.path.join(pkg_dir, "config", "")),
            mode,
            TextSubstitution(text="/decision.yaml"),
        ],
        description="决策参数文件路径",
    )

    start_decision = Node(
        package="sentry_decision",
        executable="sentry_decision_node",
        name="sentry_decision",
        parameters=[
            LaunchConfiguration("params_file"),
            {"decision_source_mode": decision_source_mode},
        ],
        output="screen",
    )

    return LaunchDescription([
        declare_mode_cmd,
        declare_decision_source_mode_cmd,
        declare_params_file_cmd,
        start_decision,
    ])
