# pyright: reportMissingImports=false, reportAttributeAccessIssue=false

"""启动隔离的时序/故障注入链，由 verify_fault_injection 独占 /clock 和输入流。"""

from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    static_extrinsic = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name="fault_static_extrinsic",
        arguments=[
            "--frame-id",
            "fault_big_yaw_link",
            "--child-frame-id",
            "fault_lio_body",
        ],
        parameters=[{"use_sim_time": True}],
    )

    sensor_pipeline = Node(
        package="sentry_sensor_pipeline",
        executable="mid360_pipeline_node",
        name="fault_mid360_pipeline",
        output="screen",
        parameters=[
            {
                "use_sim_time": True,
                "input_cloud_topic": "/fault/raw_cloud",
                "input_imu_topic": "/fault/raw_imu",
                "require_custom_msg": False,
                "input_cloud_frame": "fault_lio_body",
                "input_imu_frame": "fault_lio_body",
                "output_cloud_topic": "/fault/cloud",
                "output_imu_topic": "/fault/imu",
                "output_health_topic": "/fault/sensor_health",
                "output_imu_frame": "fault_lio_body",
                "min_cloud_hz": 5.0,
                "min_imu_hz": 40.0,
                "window_s": 0.5,
                "health_publish_hz": 20.0,
            }
        ],
    )

    pose_adapter = Node(
        package="sentry_localization",
        executable="pose_adapter_node",
        name="fault_pose_adapter",
        output="screen",
        parameters=[
            {
                "use_sim_time": True,
                "input_odom_topic": "/fault/lio_odom",
                "output_odom_topic": "/fault/odom",
                "health_topic": "/fault/localization_status",
                "odom_frame": "fault_odom",
                "fake_base_frame": "fault_fake_yaw_base",
                "big_yaw_frame": "fault_big_yaw_link",
                "lio_body_frame": "fault_lio_body",
                "expected_lio_parent_frame_id": "camera_init",
                "expected_lio_child_frame_id": "body",
                "lio_timeout_s": 0.3,
                "z_offset": 0.0,
            }
        ],
    )

    cmd_vel_adapter = Node(
        package="sentry_frame_adapter",
        executable="cmd_vel_adapter_node",
        name="fault_cmd_vel_adapter",
        output="screen",
        parameters=[
            {
                "use_sim_time": True,
                "source_frame": "fault_fake_yaw_base",
                "target_frame": "fault_big_yaw_link",
                "cmd_vel_timeout_s": 0.3,
                "spin_timeout_s": 0.2,
                "tf_timeout_s": 0.3,
                "publish_rate_hz": 50.0,
            }
        ],
        remappings=[
            ("cmd_vel_nav2_result", "/fault/cmd_vel_nav2_result"),
            ("cmd_vel", "/fault/cmd_vel_sim"),
            ("sentry_frame_adapter/status", "/fault/frame_status"),
        ],
    )

    chassis_executor = Node(
        package="sentry_simulation",
        executable="sim_chassis_executor",
        name="fault_chassis_executor",
        output="screen",
        parameters=[
            {
                "use_sim_time": True,
                "input_topic": "/fault/cmd_vel_sim",
                "output_topic": "/fault/cmd_vel_chassis",
                "joint_states_topic": "/fault/joint_states",
                "gimbal_joint_name": "chassis_to_big_yaw",
                "input_timeout_s": 0.3,
                "joint_timeout_s": 0.3,
                "publish_rate_hz": 50.0,
            }
        ],
    )

    return LaunchDescription(
        [
            static_extrinsic,
            sensor_pipeline,
            pose_adapter,
            cmd_vel_adapter,
            chassis_executor,
        ]
    )
