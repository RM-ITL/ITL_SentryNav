# pyright: reportMissingImports=false, reportAttributeAccessIssue=false

"""AMCL localization + optional map_server for sisyphus_nav.

If the *map* argument is non-empty, a map_server node is started alongside
AMCL; otherwise only AMCL is launched.  A lifecycle manager brings up all
started nodes automatically.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def _launch_setup(context, *args, **kwargs):
    use_sim_time = LaunchConfiguration("use_sim_time")
    params_file = LaunchConfiguration("params_file")
    map_yaml = LaunchConfiguration("map")

    amcl_node = Node(
        package="nav2_amcl",
        executable="amcl",
        name="amcl",
        output="screen",
        parameters=[params_file, {"use_sim_time": use_sim_time}],
    )

    nodes = [amcl_node]
    lifecycle_node_names = ["amcl"]

    map_value = context.launch_configurations.get("map", "")
    if map_value:
        map_server_node = Node(
            package="nav2_map_server",
            executable="map_server",
            name="map_server",
            output="screen",
            parameters=[{"yaml_filename": map_yaml, "use_sim_time": use_sim_time}],
        )
        nodes.append(map_server_node)
        lifecycle_node_names = ["map_server", "amcl"]

    lifecycle_manager = Node(
        package="nav2_lifecycle_manager",
        executable="lifecycle_manager",
        name="lifecycle_manager_localization",
        output="screen",
        parameters=[{
            "autostart": True,
            "node_names": lifecycle_node_names,
            "use_sim_time": use_sim_time,
        }],
    )
    nodes.append(lifecycle_manager)

    return nodes


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription([
        DeclareLaunchArgument(
            "use_sim_time",
            default_value="false",
            description="Use simulation (Gazebo) clock if true.",
        ),
        DeclareLaunchArgument(
            "map",
            default_value="",
            description="Full path to map YAML file.  If empty, map_server "
                        "is not started.",
        ),
        DeclareLaunchArgument(
            "params_file",
            default_value=PathJoinSubstitution([
                FindPackageShare("sisyphus_nav"),
                "config",
                "nav2_params.yaml",
            ]),
            description="Full path to the Nav2 parameters YAML file.",
        ),
        OpaqueFunction(function=_launch_setup),
    ])
