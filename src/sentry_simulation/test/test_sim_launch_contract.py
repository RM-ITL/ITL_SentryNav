"""仿真 launch 与桥接配置的契约检查。

重点是"仿真与实车共用同一套定位/导航配置"这条原则：话题名一致、frame 名一致，
差异只允许出现在 use_sim_time 和 profile 选择上。任何在仿真里另开分支的接线都会
让仿真结论失去迁移价值。
"""

from pathlib import Path

import pytest
import yaml


def _pkg_dir() -> Path:
    return Path(__file__).parents[1]


@pytest.fixture(scope="module")
def bridge_config() -> list:
    path = _pkg_dir() / "config" / "ros_gz_bridge.yaml"
    return yaml.safe_load(path.read_text(encoding="utf-8"))


@pytest.fixture(scope="module")
def launch_source() -> str:
    return (_pkg_dir() / "launch" / "gazebo.launch.py").read_text(encoding="utf-8")


def _by_ros_topic(config: list) -> dict:
    return {entry["ros_topic_name"]: entry for entry in config}


def test_bridge_publishes_the_same_imu_topic_the_real_vehicle_uses(bridge_config):
    # 实车 livox 驱动发 /livox/imu，由 sentry_sensor_pipeline 规范化。仿真必须同名，
    # 否则要为仿真单开一份 pipeline 配置。
    topics = _by_ros_topic(bridge_config)
    assert "/livox/imu" in topics
    assert topics["/livox/imu"]["ros_type_name"] == "sensor_msgs/msg/Imu"


def test_bridged_cloud_goes_through_the_adapter_before_the_real_topic_name(bridge_config):
    # Ignition 点云缺 per-point `time` 字段、且用 ±inf 表示无回波，不能直接当实车话题
    # 用（Point-LIO 的 VELO16 分支会退化到按 yaw 反推时间的错误路径）。
    # 桥出 _raw，由 sim_cloud_adapter 补齐后再以实车话题名发出。
    topics = _by_ros_topic(bridge_config)
    assert "/livox/lidar/pointcloud_raw" in topics
    assert topics["/livox/lidar/pointcloud_raw"]["ros_type_name"] == "sensor_msgs/msg/PointCloud2"
    # 桥本身不得直接占用实车话题名，否则会与 adapter 的输出冲突。
    assert "/livox/lidar/pointcloud" not in topics

    launch = (_pkg_dir() / "launch" / "gazebo.launch.py").read_text(encoding="utf-8")
    assert '"input_topic": "/livox/lidar/pointcloud_raw"' in launch
    assert '"output_topic": "/livox/lidar/pointcloud"' in launch


def test_bridge_provides_a_simulation_clock(bridge_config):
    # 所有节点将以 use_sim_time:=true 运行，没有 /clock 会全部停在等待时间。
    topics = _by_ros_topic(bridge_config)
    assert "/clock" in topics
    assert topics["/clock"]["ros_type_name"] == "rosgraph_msgs/msg/Clock"


def test_ground_truth_odometry_is_not_wired_into_the_navigation_chain(bridge_config):
    # 真值 odom 只能用于对照。若它占用 /odom，导航链就绕过了 Point-LIO ->
    # pose_adapter 这条被验证对象，仿真变成自证。
    topics = _by_ros_topic(bridge_config)
    assert "/odom" not in topics
    assert "/sim/odometry_gt" in topics


def test_gz_sensor_paths_match_the_model_link_names(bridge_config):
    # Ignition 话题路径按 world/model/link/sensor 拼，link 名写错则话题不存在，
    # 现象是"仿真在跑但一直没有点云"，很难定位。
    topics = _by_ros_topic(bridge_config)
    lidar = topics["/livox/lidar/pointcloud_raw"]["gz_topic_name"]
    imu = topics["/livox/imu"]["gz_topic_name"]
    assert lidar == (
        "/world/default/model/sentry/link/mid360/sensor/mid360_lidar/scan/points"
    ), lidar
    assert imu == (
        "/world/default/model/sentry/link/mid360_imu/sensor/mid360_imu/imu"
    ), imu


def test_launch_defaults_to_headless(launch_source):
    # 沙盒与 CI 无法渲染 GUI；默认必须无头，否则自动化验证直接失败。
    assert '"headless",\n                default_value="true"' in launch_source


def test_launch_fails_fast_on_a_missing_world(launch_source):
    # 世界名写错时 ign gazebo 会起一个空世界并静默运行，现象是"节点都在但没有点云"。
    assert "仿真世界不存在" in launch_source
    assert "os.path.isfile(world_path)" in launch_source


def test_launch_does_not_start_localization_or_navigation(launch_source):
    # 仿真只提供传感器数据，定位与导航必须复用实车 launch。
    for forbidden in ("localization.launch.py", "sisyphus_bringup", "point_lio"):
        assert forbidden not in launch_source, forbidden


def test_sensors_override_ignition_frame_ids_to_the_real_frame_names():
    # Ignition 默认给 frame_id 填内部名（"sentry/mid360/mid360_lidar"），TF 树里不存在，
    # 下游查变换会全部失败，现象是"点云有但 costmap 空"。ignition_frame_id 覆盖成 URDF
    # 里的真实 frame。IMU 刻意用驱动侧的 livox_frame，让 sentry_sensor_pipeline 的
    # 规范化层在仿真里也走同一条代码路径。
    sdf = (_pkg_dir() / "models" / "sentry" / "model.sdf").read_text(encoding="utf-8")
    assert "<ignition_frame_id>mid360_frame</ignition_frame_id>" in sdf
    assert "<ignition_frame_id>livox_frame</ignition_frame_id>" in sdf


def test_sensors_do_not_pin_explicit_gz_topics():
    # 显式 <topic> 会覆盖 Ignition 默认的世界作用域路径，而 ros_gz_bridge.yaml 正是按
    # 那个路径拼的。实测踩过：写了 <topic> 后传感器发到 /mid360/points，桥接静默不工作。
    sdf = (_pkg_dir() / "models" / "sentry" / "model.sdf").read_text(encoding="utf-8")
    assert "<topic>mid360/points</topic>" not in sdf
    assert "<topic>mid360/imu</topic>" not in sdf
