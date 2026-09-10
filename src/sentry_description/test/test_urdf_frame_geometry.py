"""URDF 外参链的几何断言。

这里锁定的不是"参数写了什么"，而是"算出来的变换是什么形状"。动机来自一次真实
故障：loam_interface 的坐标前缀曾被配成单位变换，导致 odom 原点停在 IMU 高度
（离地 0.4969 m），而下游 costmap 按绝对 z 过滤障碍，local 障碍层只剩 3 mm 有效
切片、近乎恒空——配置每一项单独看都"合理"，只有把整条链乘起来才暴露问题。
"""

import math
import subprocess
from pathlib import Path
from xml.etree import ElementTree

import pytest

# 雷达安装 preset 及其派生量（与 sentry.urdf.xacro 的 preset 表同源）：
#   legacy       老哨兵：正装 + roll -58.0645°，IMU 离地 0.49690（历史基线）
#   inverted_520 新哨兵高度实测标称（SW 522.1 mm、带载约 519 mm）：点云原点离地
#                520 mm；当前方向候选为官方 -Y 朝车前、水平倒置。IMU 离地 0.56412
#                （倒置设备里 IMU 在点云原点上方 44.12 mm）；方向仍待现场确认。
MID360_MOUNT_ROLL = -1.013416985

PRESETS = {
    "legacy": {"imu_height": 0.49690},
    "inverted_520": {"imu_height": 0.56412},
}

TOLERANCE = 1e-6


def _urdf_path() -> Path:
    return Path(__file__).parents[1] / "urdf" / "sentry.urdf.xacro"


def _load_joints(lidar_mount: str = "legacy") -> dict:
    """展开 xacro（可选 preset）并按 child link 名索引所有 joint 的 origin。"""
    command = [
        "xacro",
        str(_urdf_path()),
        f"lidar_mount:={lidar_mount}",
    ]
    expanded = subprocess.run(
        command,
        check=True,
        capture_output=True,
        text=True,
    ).stdout
    root = ElementTree.fromstring(expanded)

    joints = {}
    for joint in root.findall("joint"):
        child = joint.find("child")
        parent = joint.find("parent")
        origin = joint.find("origin")
        if child is None or parent is None:
            continue
        xyz = (0.0, 0.0, 0.0)
        rpy = (0.0, 0.0, 0.0)
        if origin is not None:
            if origin.get("xyz"):
                xyz = tuple(float(v) for v in origin.get("xyz").split())
            if origin.get("rpy"):
                rpy = tuple(float(v) for v in origin.get("rpy").split())
        joints[child.get("link")] = {
            "parent": parent.get("link"),
            "xyz": xyz,
            "rpy": rpy,
        }
    return joints


def _matmul(a: list, b: list) -> list:
    return [[sum(a[i][k] * b[k][j] for k in range(4)) for j in range(4)] for i in range(4)]


def _homogeneous(xyz: tuple, rpy: tuple) -> list:
    """URDF 的 rpy 是固定轴 R = Rz(yaw) @ Ry(pitch) @ Rx(roll)。"""
    roll, pitch, yaw = rpy
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    rot = [
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp, cp * sr, cp * cr],
    ]
    return [
        [rot[0][0], rot[0][1], rot[0][2], xyz[0]],
        [rot[1][0], rot[1][1], rot[1][2], xyz[1]],
        [rot[2][0], rot[2][1], rot[2][2], xyz[2]],
        [0.0, 0.0, 0.0, 1.0],
    ]


def _transform_from_root(joints: dict, link: str) -> list:
    """算 TF(fake_yaw_base <- link)，沿 parent 链上溯。"""
    identity = [[1.0 if i == j else 0.0 for j in range(4)] for i in range(4)]
    chain = []
    current = link
    while current in joints:
        chain.append(joints[current])
        current = joints[current]["parent"]
    assert current == "fake_yaw_base", f"{link} 未挂在 fake_yaw_base 下，实际根为 {current}"

    result = identity
    for joint in reversed(chain):
        result = _matmul(result, _homogeneous(joint["xyz"], joint["rpy"]))
    return result


def _invert(t: list) -> list:
    rot_t = [[t[j][i] for j in range(3)] for i in range(3)]
    trans = [t[i][3] for i in range(3)]
    neg = [-sum(rot_t[i][k] * trans[k] for k in range(3)) for i in range(3)]
    return [
        [rot_t[0][0], rot_t[0][1], rot_t[0][2], neg[0]],
        [rot_t[1][0], rot_t[1][1], rot_t[1][2], neg[1]],
        [rot_t[2][0], rot_t[2][1], rot_t[2][2], neg[2]],
        [0.0, 0.0, 0.0, 1.0],
    ]


@pytest.mark.parametrize("preset", ["inverted_580", "unknown"])
def test_xacro_rejects_retired_or_unknown_mount_presets(preset):
    result = subprocess.run(
        ["xacro", str(_urdf_path()), f"lidar_mount:={preset}"],
        capture_output=True,
        text=True,
    )
    assert result.returncode != 0, preset
    assert "unknown_lidar_mount_preset" in result.stderr, result.stderr


@pytest.fixture(scope="module", params=sorted(PRESETS), ids=sorted(PRESETS))
def preset_name(request) -> str:
    """当前雷达安装 preset 名。joints 与各断言均经由它配对，避免笛卡尔积。"""
    return request.param


@pytest.fixture(scope="module")
def joints(preset_name) -> dict:
    return _load_joints(preset_name)


def test_xacro_expands_and_declares_the_odom_landing_frames(joints):
    for link in ("mid360_imu_frame", "mid360_imu_level_frame", "mid360_imu_ground_frame"):
        assert link in joints, link


def test_loam_interface_prefix_is_a_pure_vertical_translation(joints, preset_name):
    # loam_interface 左乘 TF(base_frame <- lidar_frame)。本仓配成
    # base_frame=mid360_imu_ground_frame, lidar_frame=mid360_imu_level_frame，
    # 该变换必须是纯竖直平移：任何残余旋转都会整幅倾斜障碍点云（D1 的老故障），
    # 任何水平平移都会让障碍在 XY 上偏移。平移量 = IMU 离地高度，逐 preset 锁定。
    ground = _transform_from_root(joints, "mid360_imu_ground_frame")
    level = _transform_from_root(joints, "mid360_imu_level_frame")
    prefix = _matmul(_invert(ground), level)

    for i in range(3):
        for j in range(3):
            expected = 1.0 if i == j else 0.0
            assert abs(prefix[i][j] - expected) < TOLERANCE, ("rotation", i, j, prefix[i][j])

    assert abs(prefix[0][3]) < TOLERANCE, prefix[0][3]
    assert abs(prefix[1][3]) < TOLERANCE, prefix[1][3]
    expected_height = PRESETS[preset_name]["imu_height"]
    assert abs(prefix[2][3] - expected_height) < 1e-4, (preset_name, prefix[2][3])


def test_level_frame_sits_exactly_above_the_real_imu(joints):
    # level frame 只是"IMU 位置 + 水平姿态"。若它的 XY 与真 IMU 不重合，
    # 上面那条纯平移断言仍会通过，但障碍点云会被平移到错误的水平位置。
    imu = _transform_from_root(joints, "mid360_imu_frame")
    level = _transform_from_root(joints, "mid360_imu_level_frame")
    for axis in (0, 1, 2):
        assert abs(imu[axis][3] - level[axis][3]) < 1e-4, (axis, imu[axis][3], level[axis][3])


def test_real_imu_frame_carries_the_mount_orientation(joints, preset_name):
    # 反向保护：mid360_imu_frame 必须仍带安装姿态（与 Point-LIO 的 body 语义一致）。
    # 若哪天有人"顺手把它摆平"，Point-LIO 的 body 语义就与 TF 树脱节。
    #   legacy       ：雷达 z 轴相对竖直倾斜 roll -58.0645°，imu[2][2] = cos(roll)。
    #   inverted_520 ：水平倒置，雷达 z 轴朝下，imu[2][2] = -1。
    imu = _transform_from_root(joints, "mid360_imu_frame")
    if preset_name == "legacy":
        assert abs(imu[2][2] - math.cos(MID360_MOUNT_ROLL)) < 1e-4, imu[2][2]
    else:
        assert abs(imu[2][2] - (-1.0)) < 1e-4, imu[2][2]


def test_ground_frame_is_at_chassis_bottom(joints):
    # 地面基准取底盘下沿：fake_yaw_base -> chassis_link 为 -0.10，chassis 高 0.12。
    ground = _transform_from_root(joints, "mid360_imu_ground_frame")
    footprint = _transform_from_root(joints, "base_footprint")
    assert abs(ground[2][3] - footprint[2][3]) < TOLERANCE
    assert abs(footprint[2][3] - (-0.16)) < TOLERANCE, footprint[2][3]


@pytest.mark.parametrize("preset", sorted(PRESETS))
def test_inverted_preset_points_lidar_minus_y_forward_and_z_down(preset):
    # inverted_520 的当前安装语义断言（方向候选，仍待新车现场复核）：
    #   雷达官方 -Y 朝车前（fake_yaw_base +X）；
    #   雷达官方 +Z 朝下（倒置）；
    #   官方 +X 由右手系唯一确定为朝车右（fake_yaw_base -Y）。
    # 若有人改错了 rpy 的 yaw 或 roll 分量，这里会定向报红。
    joints = _load_joints(preset)
    lidar = _transform_from_root(joints, "mid360_frame")

    if preset == "legacy":
        # 对照组：legacy 雷达 +X 与车前同向（仅 roll，无 yaw/翻转）。
        for axis in range(3):
            expected = 1.0 if axis == 0 else 0.0
            assert abs(lidar[0][axis] - expected) < TOLERANCE, (axis, lidar[0])
        return

    # 列向量 = 雷达各轴在 fake_yaw_base 下的方向
    lidar_x = [lidar[0][0], lidar[1][0], lidar[2][0]]
    lidar_y = [lidar[0][1], lidar[1][1], lidar[2][1]]
    lidar_z = [lidar[0][2], lidar[1][2], lidar[2][2]]

    # 雷达 +Y 朝车后 => -Y 朝车前
    assert [-v for v in lidar_y] == pytest.approx([1.0, 0.0, 0.0], abs=1e-9), lidar_y
    assert lidar_z == pytest.approx([0.0, 0.0, -1.0], abs=1e-9), lidar_z
    assert lidar_x == pytest.approx([0.0, -1.0, 0.0], abs=1e-9), lidar_x
