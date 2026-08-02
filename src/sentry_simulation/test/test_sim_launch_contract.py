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


def _bringup_source() -> str:
    return (_pkg_dir() / "launch" / "simulation_bringup.launch.py").read_text(
        encoding="utf-8"
    )


def test_bringup_closes_the_control_loop():
    # 曾经的缺陷：README 声明 cmd_vel_adapter 输出重映射到 /cmd_vel_sim，但 bringup
    # 根本没启动 cmd_vel_adapter。结果是 Nav2 的速度停在 /cmd_vel_nav2_result、
    # 车不动、Point-LIO 永远观测到静止，整个"规划→运动→重新观测"的环是断的。
    # 静止下 MPPI 输出、goal checker、避障、TF 外推全都验不到。
    source = _bringup_source()
    assert "cmd_vel_adapter.launch.py" in source
    assert '"output_cmd_vel_topic": "/cmd_vel_sim"' in source


def test_bringup_reuses_the_real_vehicle_cmd_vel_adapter():
    # 必须复用实车节点（同一套 TF 查询与失效语义），不能为仿真另写一个转发器——
    # 否则 cmd_vel_adapter 的旋转方向/失效行为在仿真里得不到验证。
    source = _bringup_source()
    assert "sentry_frame_adapter" in source
    # 不允许出现仿真专属的速度转发实现。
    assert "cmd_vel_sim_publisher" not in source


def test_cmd_vel_adapter_starts_after_pose_adapter_publishes_tf():
    # cmd_vel_adapter 依赖 fake_yaw_base->big_yaw_link（由 pose_adapter 发）。
    # 早于定位启动会让它持续输出零速并刷 tf_unavailable。
    source = _bringup_source()
    localization_at = source.index("actions=[localization]")
    adapter_at = source.index("actions=[cmd_vel_adapter]")
    navigation_at = source.index("actions=[navigation]")
    assert localization_at < adapter_at < navigation_at


def test_sim_frame_semantics_limitation_is_documented():
    # mecanum 插件按 chassis 系解释速度，而 cmd_vel_adapter 输出 big_yaw_link 系。
    # 当前二者等价只因为 chassis_to_big_yaw 关节无驱动（相对 yaw 恒 0）。
    # 这条限制必须写在 SDF 里，否则将来加小陀螺时会以"车走偏"的形式暴露。
    sdf = (_pkg_dir() / "models" / "sentry" / "model.sdf").read_text(encoding="utf-8")
    # 注意匹配的是 systems::JointController，不能只查 "JointController"——
    # SDF 里另有 JointStatePublisher（只读关节状态），名字含同一子串。
    assert "systems::JointController" not in sdf, (
        "给 chassis_to_big_yaw 加了驱动就必须在 mecanum 插件前补一级 "
        "big_yaw_link -> chassis 旋转，否则速度会被按错误的系解释"
    )
    assert "big_yaw_link" in sdf and "chassis" in sdf
    assert "小陀螺" in sdf
    # 云台关节必须是 fixed。写成 revolute 而无驱动 => 它变成自由摆，把假 yaw 注入
    # TF(fake_yaw_base <- big_yaw_link)，cmd_vel_adapter 照假 yaw 旋转速度，车原地
    # 打转（实测 path 累计 114 m 而净位移 0.16 m）。
    assert '<joint name="chassis_to_big_yaw" type="fixed">' in sdf


def test_mecanum_command_topic_matches_ignitions_hardcoded_name(bridge_config):
    # Ignition 6 的 MecanumDrive 没有 <topic> 参数，命令话题硬编码为
    # /model/<model_name>/cmd_vel。写 <topic> 会被静默忽略，症状极具误导性：
    # 话题有发布者、SDF 校验 Valid、JointStatePublisher 正常，但轮子关节角恒为 0，
    # Nav2 只报 "Failed to make progress"。
    topics = _by_ros_topic(bridge_config)
    assert "/cmd_vel_sim" in topics
    entry = topics["/cmd_vel_sim"]
    assert entry["gz_topic_name"] == "/model/sentry/cmd_vel", entry["gz_topic_name"]
    assert entry["direction"] == "ROS_TO_GZ"

    sdf = (_pkg_dir() / "models" / "sentry" / "model.sdf").read_text(encoding="utf-8")
    assert "<topic>cmd_vel_sim</topic>" not in sdf


def test_robot_state_publisher_starts_before_the_tf_consumers():
    # RSP 发布 URDF 静态 TF（含 big_yaw_link）。pose_adapter 与 cmd_vel_adapter 都要查
    # 这条链。原先 RSP 跟在 sisyphus_bringup 里（t=16 s）比两个 adapter 晚，导致它们卡在
    # "big_yaw_link does not exist"，cmd_vel_adapter 按失效语义持续输出零速——实测
    # 501 条消息全为 0，Nav2 因此永远 Failed to make progress。
    source = _bringup_source()
    rsp_at = source.index("actions=[robot_state_publisher]")
    loc_at = source.index("actions=[localization]")
    adapter_at = source.index("actions=[cmd_vel_adapter]")
    assert rsp_at < loc_at < adapter_at

    # 不能同时起两份 RSP（会重复发同一批静态 TF）。
    assert '"start_robot_state_publisher": "false"' in source


def _navigation_include_block() -> str:
    """只取 navigation = IncludeLaunchDescription(...) 这一段。

    必须限定范围：整个文件里 "use_sim_time": "true" 出现在四个 include 块中，
    "remote_navigation.rviz" 也出现在 DeclareLaunchArgument 的默认值里。
    在全文上做 `in source` 断言会恒真——那是装饰判据，不是判据。
    """
    source = _bringup_source()
    start = source.index("navigation = IncludeLaunchDescription(")
    end = source.index("return LaunchDescription(", start)
    return source[start:end]


def test_bringup_passes_an_explicit_rviz_config():
    # 曾经的缺陷：bringup 只透传 use_rviz、不透传 rviz_config。
    # sisyphus_bringup 在 rviz_config 为空时会去找
    # nav2_bringup/rviz/nav2_default_view.rviz，而本机并未安装 nav2_bringup
    # （`ros2 pkg prefix nav2_bringup` → Package not found）。它的 except 分支
    # 返回空字符串，RViz 于是以 `arguments=[]` 启动——开出来是一个只有 Grid 的
    # 空白窗口：没有 TF、没有机器人模型、没有 costmap、没有 /plan。
    #
    # 现象极具误导性：进程起来了、日志无报错、话题也都在发，只是 RViz 里什么都没有，
    # 很容易被当成"仿真没跑起来"而去查 Gazebo 或定位链。
    block = _navigation_include_block()
    assert '"rviz_config"' in block, (
        "simulation_bringup 必须在 navigation 的 launch_arguments 里显式透传"
        " rviz_config；只声明 DeclareLaunchArgument 而不传下去等于没传，"
        " sisyphus_bringup 会 fallback 到未安装的 nav2_bringup，退化成空白 RViz。"
    )


def test_bringup_rviz_config_defaults_to_the_in_repo_view():
    """默认必须指向本仓自己的配置（Fixed Frame=map，含 TF/机器人/地图/costmap/plan）。

    断言的是 PathJoinSubstitution 里的**路径片段**，不是文件里出现过这个文件名——
    description 文本里也写着 remote_navigation.rviz，只做子串查找会恒真。
    """
    source = _bringup_source()
    assert '"rviz", "remote_navigation.rviz"' in source, (
        "rviz_config 的 default_value 必须是 PathJoinSubstitution([...,"
        ' "rviz", "remote_navigation.rviz"])。'
    )


def test_bringup_rviz_runs_on_simulation_time():
    # RViz 必须以 use_sim_time 运行。仿真节点的时间戳是 sim time（从 0 开始），
    # 而 wall time 是 1.7e9 量级；两者相差十几亿秒，RViz 会把所有 TF 判成过期，
    # 机器人和 TF 一律显示不出来。
    #
    # RViz 节点在 sisyphus_bringup 内部以传入的 use_sim_time 作为 parameters 启动，
    # 所以这里断言的是 navigation 块里传下去的那个值。
    block = _navigation_include_block()
    assert '"use_sim_time": "true"' in block
