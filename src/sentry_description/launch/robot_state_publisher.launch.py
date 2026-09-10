# pyright: reportMissingImports=false, reportAttributeAccessIssue=false

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import Command, FindExecutable, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description() -> LaunchDescription:
    use_sim_time = LaunchConfiguration("use_sim_time")
    lidar_mount = LaunchConfiguration("lidar_mount")

    robot_description = ParameterValue(
        Command([
            FindExecutable(name="xacro"),
            " ",
            PathJoinSubstitution([
                FindPackageShare("sentry_description"),
                "urdf",
                "sentry.urdf.xacro",
            ]),
            " lidar_mount:=", lidar_mount,
        ]),
        value_type=str,
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            "use_sim_time",
            default_value="false",
            description="Use simulation clock",
        ),
        DeclareLaunchArgument(
            "lidar_mount",
            default_value="legacy",
            choices=["legacy", "inverted_520"],
            description=(
                "雷达安装 preset：legacy=老哨兵（roll -58.0645°，IMU 离地 0.49690）；"
                "inverted_520=新哨兵当前倒置标称（点云原点离地 520 mm、IMU 离地"
                " 0.56412；方向、水平偏置与随动关系仍待现场确认）。"
            ),
        ),
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            name="robot_state_publisher",
            output="screen",
            parameters=[{
                "robot_description": robot_description,
                "use_sim_time": use_sim_time,
            }],
        ),
    ])
