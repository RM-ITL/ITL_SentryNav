"""仿真 SDF 与实车 URDF 的几何一致性（逐雷达安装 preset）。

为什么必须锁死：仿真存在的唯一目的是回答"实车上会发生什么"。costmap 高度门是否
错位，完全取决于 odom 原点离地多高（legacy 0.49690 m / inverted_520 0.56412 m），
而那个高度由雷达安装几何决定。若仿真模型的安装几何与 URDF 不同（上游 pb2025 就是
0.3806 m），仿真里"高度门正常"的结论无法迁移到实车——这正是那个 bug 逃过历次
验证的同类盲区。

本测试直接读两个文件的数值并逐项比对，不依赖 ROS 运行时。每个可仿真 preset 一对文件：

  legacy        models/sentry/model.sdf          vs xacro（默认 legacy）
  inverted_520  models/sentry_inverted/model.sdf vs xacro lidar_mount:=inverted_520

`inverted_520` 的点云原点高度以 SW 522.1 mm 与带载尺量约 519 mm 取 520 mm 工作标称；
方向与水平偏置仍是待现场复核的候选。旧 `inverted_580` 只保留在历史记录中，不再是
可展开或可启动的当前 preset。
"""

import math
import subprocess
from pathlib import Path
from xml.etree import ElementTree

import pytest

TOLERANCE = 1e-9

# URDF 名 -> SDF 名。只列参与雷达安装链的 frame。
FRAME_MAP = {
    "big_yaw_link": "big_yaw",
    "mid360_frame": "mid360",
    "mid360_imu_frame": "mid360_imu",
}

# 各 preset 的 SDF 模型目录、xacro 展开参数与期望 IMU 离地高度
# （= loam_interface 落地平移量，由 URDF 的 level/ground frame 派生）。
VARIANTS = {
    "legacy": {
        "model_dir": "sentry",
        "xacro_args": [],
        "imu_height": 0.49690,
    },
    "inverted_520": {
        "model_dir": "sentry_inverted",
        "xacro_args": ["lidar_mount:=inverted_520"],
        # 倒置设备里 IMU 在点云原点上方 44.12 mm：0.52 + 0.04412
        "imu_height": 0.56412,
    },
}


def _repo_src() -> Path:
    return Path(__file__).parents[2]


def _sdf_root(model_dir: str) -> ElementTree.Element:
    path = _repo_src() / "sentry_simulation" / "models" / model_dir / "model.sdf"
    return ElementTree.parse(path).getroot()


def _urdf_root(xacro_args: list) -> ElementTree.Element:
    xacro_path = _repo_src() / "sentry_description" / "urdf" / "sentry.urdf.xacro"
    expanded = subprocess.run(
        ["xacro", str(xacro_path), *xacro_args], check=True, capture_output=True, text=True
    ).stdout
    return ElementTree.fromstring(expanded)


def _parse_triplet(text: str) -> tuple:
    return tuple(float(v) for v in text.split())


def _rpy_matrix(rpy: tuple) -> list:
    """URDF/SDF 的固定轴约定 R = Rz(yaw) @ Ry(pitch) @ Rx(roll)。"""
    roll, pitch, yaw = rpy
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    return [
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp, cp * sr, cp * cr],
    ]


@pytest.fixture(scope="module", params=sorted(VARIANTS), ids=sorted(VARIANTS))
def variant(request) -> dict:
    data = dict(VARIANTS[request.param])
    data["name"] = request.param
    return data


@pytest.fixture(scope="module")
def sdf_poses(variant) -> dict:
    """按 link 名索引 SDF 的 pose，返回 (relative_to, xyz, rpy)。"""
    model = _sdf_root(variant["model_dir"]).find("model")
    assert model is not None
    poses = {}
    for link in model.findall("link"):
        pose = link.find("pose")
        if pose is None or not pose.text:
            continue
        values = _parse_triplet(pose.text)
        poses[link.get("name")] = {
            "relative_to": pose.get("relative_to"),
            "xyz": values[:3],
            "rpy": values[3:6] if len(values) >= 6 else (0.0, 0.0, 0.0),
        }
    return poses


@pytest.fixture(scope="module")
def urdf_joints(variant) -> dict:
    """按 child link 名索引 URDF 的 joint origin。"""
    joints = {}
    for joint in _urdf_root(variant["xacro_args"]).findall("joint"):
        child = joint.find("child")
        parent = joint.find("parent")
        origin = joint.find("origin")
        if child is None or parent is None:
            continue
        xyz = (0.0, 0.0, 0.0)
        rpy = (0.0, 0.0, 0.0)
        if origin is not None:
            if origin.get("xyz"):
                xyz = _parse_triplet(origin.get("xyz"))
            if origin.get("rpy"):
                rpy = _parse_triplet(origin.get("rpy"))
        joints[child.get("link")] = {
            "parent": parent.get("link"),
            "xyz": xyz,
            "rpy": rpy,
        }
    return joints


def test_sdf_declares_every_frame_in_the_lidar_mount_chain(sdf_poses):
    for urdf_name, sdf_name in FRAME_MAP.items():
        assert sdf_name in sdf_poses, f"{sdf_name}（对应 URDF 的 {urdf_name}）缺失"


def test_mid360_mount_offset_and_tilt_match_the_urdf(sdf_poses, urdf_joints):
    # 这一对是高度门的核心：安装偏移决定 IMU 离地多高，倾角决定点云是否被整幅旋转。
    urdf = urdf_joints["mid360_frame"]
    sdf = sdf_poses["mid360"]

    assert sdf["relative_to"] == "big_yaw", sdf["relative_to"]
    assert urdf["parent"] == "big_yaw_link", urdf["parent"]

    for axis in range(3):
        assert abs(sdf["xyz"][axis] - urdf["xyz"][axis]) < TOLERANCE, (
            axis,
            sdf["xyz"],
            urdf["xyz"],
        )
    for axis in range(3):
        assert abs(sdf["rpy"][axis] - urdf["rpy"][axis]) < TOLERANCE, (
            axis,
            sdf["rpy"],
            urdf["rpy"],
        )


def test_imu_extrinsic_matches_the_urdf(sdf_poses, urdf_joints):
    urdf = urdf_joints["mid360_imu_frame"]
    sdf = sdf_poses["mid360_imu"]

    assert sdf["relative_to"] == "mid360", sdf["relative_to"]
    assert urdf["parent"] == "mid360_frame", urdf["parent"]

    for axis in range(3):
        assert abs(sdf["xyz"][axis] - urdf["xyz"][axis]) < TOLERANCE, (
            axis,
            sdf["xyz"],
            urdf["xyz"],
        )
    # IMU 与点云坐标系同向（设备内置外参，与安装姿态无关），两边都必须是零旋转。
    assert all(abs(v) < TOLERANCE for v in sdf["rpy"]), sdf["rpy"]
    assert all(abs(v) < TOLERANCE for v in urdf["rpy"]), urdf["rpy"]


def test_big_yaw_height_above_ground_matches_the_urdf(sdf_poses, urdf_joints):
    # URDF: fake_yaw_base 离地 0.16（chassis_link -0.10 + 半高 0.06），
    #       big_yaw_link 在 fake_yaw_base 上 +0.20 => 离地 0.36。
    # SDF:  big_yaw 直接相对 base_footprint 定义。
    urdf_big_yaw_above_fake = urdf_joints["big_yaw_link"]["xyz"][2]
    urdf_ground_below_fake = -urdf_joints["base_footprint"]["xyz"][2]
    urdf_height = urdf_big_yaw_above_fake + urdf_ground_below_fake

    sdf = sdf_poses["big_yaw"]
    assert sdf["relative_to"] == "base_footprint", sdf["relative_to"]
    assert abs(sdf["xyz"][2] - urdf_height) < 1e-9, (sdf["xyz"][2], urdf_height)


def test_simulated_imu_sits_at_the_real_height_above_ground(sdf_poses, variant):
    # 端到端结论：把 SDF 的安装链乘起来（含完整 rpy，不只 roll——inverted_520 的
    # pitch/yaw 非零），IMU 离地必须正好等于 loam_interface 落地平移量。
    # 上游 pb2025 的 legacy 同款模型是 0.3806 m，直接沿用会让仿真验不出真实几何。
    big_yaw = sdf_poses["big_yaw"]
    assert big_yaw["relative_to"] == "base_footprint"

    mount = sdf_poses["mid360"]
    assert mount["relative_to"] == "big_yaw"
    rot = _rpy_matrix(mount["rpy"])
    imu_local = sdf_poses["mid360_imu"]["xyz"]
    imu_in_big_yaw = [
        mount["xyz"][i] + sum(rot[i][k] * imu_local[k] for k in range(3))
        for i in range(3)
    ]

    height = big_yaw["xyz"][2] + imu_in_big_yaw[2]
    assert abs(height - variant["imu_height"]) < 1e-4, (variant["name"], height)


def test_lidar_and_imu_sensors_are_attached_to_the_right_links(variant):
    # 桥接配置按 link 名拼 Ignition 话题路径，链错了话题就不存在。
    model = _sdf_root(variant["model_dir"]).find("model")
    sensors = {}
    for link in model.findall("link"):
        for sensor in link.findall("sensor"):
            sensors[sensor.get("name")] = (link.get("name"), sensor.get("type"))

    assert sensors.get("mid360_lidar") == ("mid360", "gpu_lidar"), sensors
    assert sensors.get("mid360_imu") == ("mid360_imu", "imu"), sensors


def test_sdf_model_name_stays_sentry_for_the_bridge_paths(variant):
    # ros_gz_bridge 的话题路径按 /world/<w>/model/sentry/... 拼，改模型名会断桥。
    model = _sdf_root(variant["model_dir"]).find("model")
    assert model.get("name") == "sentry", model.get("name")
