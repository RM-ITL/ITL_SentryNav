"""车体包络净空的几何钉扎与行为测试，不需要 ROS 运行时。

钉扎：footprint_clearance 的车体外包与世界箱体必须与生成的 SDF / 世界 SDF 逐项一致，
模型或世界改了而常量没跟上时这里失败，而不是让运行时判据静默算错。
"""

import math
from pathlib import Path
import xml.etree.ElementTree as ET

import pytest

from sentry_simulation import footprint_clearance as fc

EXPECTED_COLLISION_LINKS = {
    "chassis", "big_yaw",
    "front_left_wheel", "front_right_wheel", "rear_left_wheel", "rear_right_wheel",
}


def _pkg_dir() -> Path:
    return Path(__file__).parents[1]


def _pose(element) -> list:
    pose = element.find("pose")
    if pose is None or not (pose.text or "").strip():
        return [0.0] * 6
    return [float(value) for value in pose.text.split()]


@pytest.mark.parametrize("model_dir", ["sentry", "sentry_inverted"])
def test_robot_extent_matches_the_generated_model(model_dir):
    model = ET.parse(_pkg_dir() / "models" / model_dir / "model.sdf").getroot().find("model")
    links = {link.get("name"): link for link in model.findall("link")}
    joints = {joint.get("name"): joint for joint in model.findall("joint")}
    assert {name for name, link in links.items() if link.findall("collision")} == EXPECTED_COLLISION_LINKS
    # 真值 OdometryPublisher 报的是模型位姿；base_footprint 必须与模型原点重合。
    assert _pose(links["base_footprint"]) == [0.0] * 6

    half_x = half_y = 0.0
    chassis_pose = _pose(links["chassis"])
    assert links["chassis"].find("pose").get("relative_to") == "base_footprint"
    assert chassis_pose[0:2] == [0.0, 0.0] and chassis_pose[5] == 0.0
    for collision in links["chassis"].findall("collision"):
        pose = _pose(collision)
        assert pose[0:2] == [0.0, 0.0] and pose[5] == 0.0
        sx, sy, _ = (float(v) for v in collision.findtext("geometry/box/size").split())
        half_x, half_y = max(half_x, sx / 2), max(half_y, sy / 2)

    for name in ("front_left", "front_right", "rear_left", "rear_right"):
        joint = joints[f"{name}_wheel_joint"]
        assert joint.find("pose").get("relative_to") == "chassis"
        jx, jy, _, _, _, jyaw = _pose(joint)
        assert jyaw == 0.0
        link = links[f"{name}_wheel"]
        assert _pose(link) == [0.0] * 6
        collision = link.find("collision")
        cx, cy, _, roll, pitch, cyaw = _pose(collision)
        # 圆柱绕 x 转 90°：轴沿 y，水平投影为 2r（x）× L（y）。
        assert (cx, cy, pitch, cyaw) == (0.0, 0.0, 0.0, 0.0)
        assert roll == pytest.approx(math.pi / 2, abs=1e-6)
        radius = float(collision.findtext("geometry/cylinder/radius"))
        length = float(collision.findtext("geometry/cylinder/length"))
        half_x = max(half_x, abs(jx) + radius)
        half_y = max(half_y, abs(jy) + length / 2)

    # big_yaw 绕 z 转，按外接圆处理；它必须整体落在外包内，才不改变外包。
    yaw_pose = _pose(links["big_yaw"])
    assert yaw_pose[0:2] == [0.0, 0.0]
    sx, sy, _ = (float(v) for v in links["big_yaw"].findtext("collision/geometry/box/size").split())
    assert math.hypot(sx / 2, sy / 2) <= min(half_x, half_y)

    assert half_x == pytest.approx(fc.ROBOT_HALF_X, abs=1e-9)
    assert half_y == pytest.approx(fc.ROBOT_HALF_Y, abs=1e-9)


def test_world_boxes_match_the_world_sdf():
    world = ET.parse(_pkg_dir() / "worlds" / "height_gate_test.sdf").getroot()
    found = {}
    for model in world.iter("model"):
        if model.get("name") == "ground":
            continue
        mx, my, _, _, _, myaw = _pose(model)
        assert myaw == 0.0
        for link in model.findall("link"):
            lx, ly, _, _, _, lyaw = _pose(link)
            assert lyaw == 0.0
            for collision in link.findall("collision"):
                cx, cy, _, _, _, cyaw = _pose(collision)
                assert cyaw == 0.0
                sx, sy, _ = (float(v) for v in collision.findtext("geometry/box/size").split())
                name = model.get("name") if model.get("name") != "room_walls" else "wall_" + link.get("name")
                found[name] = (mx + lx + cx, my + ly + cy, sx / 2, sy / 2)
    assert found.keys() == fc.WORLD_BOXES.keys()
    for name, expected in fc.WORLD_BOXES.items():
        assert found[name] == pytest.approx(expected, abs=1e-9), name


MID = fc.WORLD_BOXES["obstacle_mid"]


def test_contact_distance_depends_on_the_side_not_on_a_single_center_radius():
    # 车 yaw=0：沿 y 接近（侧面在前）在车心距 0.38 接触，沿 x 接近在 0.42 接触。
    assert fc.footprint_gap(0.0, 2.0 - 0.38, 0.0, MID) == pytest.approx(0.0, abs=1e-12)
    assert fc.footprint_gap(0.0, 2.0 - 0.40, 0.0, MID) == pytest.approx(0.02)
    assert fc.footprint_gap(-0.42, 2.0, 0.0, MID) == pytest.approx(0.0, abs=1e-12)
    assert fc.footprint_gap(-0.40, 2.0, 0.0, MID) == 0.0  # 车心距 0.40 已压上箱体
    # 箱角方向：车心距 0.61 仍只剩 5 cm；旧"车心距 >= 0.40"判据会把更近的擦角放过。
    gap = fc.footprint_gap(-0.42 - 0.05 / math.sqrt(2), 2.0 - 0.38 - 0.05 / math.sqrt(2), 0.0, MID)
    assert gap == pytest.approx(0.05, abs=1e-9)


def test_rotation_swaps_the_contact_distances():
    assert fc.footprint_gap(0.0, 2.0 - 0.42, math.pi / 2, MID) == pytest.approx(0.0, abs=1e-12)
    assert fc.footprint_gap(0.0, 2.0 - 0.45, math.pi / 2, MID) == pytest.approx(0.03)


def test_min_clearance_rejects_missing_samples_and_bounds_the_unseen_motion():
    assert fc.min_clearance([]) == (None, None, None)
    single = fc.min_clearance([(0.0, 1.4, 0.0)])
    assert single[0] == "obstacle_mid" and single[1] == pytest.approx(0.22) and single[2] == single[1]

    # 两个样本都离箱 0.18，但相隔 0.3 m：中间未观测的位置只能保证 >= 0.18 - 0.15。
    sparse = fc.min_clearance([(-0.15, 1.44, 0.0), (0.15, 1.44, 0.0)])
    assert sparse[1] == pytest.approx(0.18)
    assert sparse[2] == pytest.approx(0.03)
    dense = fc.min_clearance([(x / 100.0, 1.44, 0.0) for x in range(-15, 16)])
    assert dense[2] == pytest.approx(0.175)

    # 原地转动也算位移：外接半径 × 半个转角。
    spin = fc.min_clearance([(0.0, 1.30, 0.0), (0.0, 1.30, 0.4)])
    assert spin[2] < spin[1] - 0.5 * fc.ROBOT_CIRCUMRADIUS * 0.4 + 1e-12

    # 轨迹穿过箱体：采样间隙为 0，证据下界 <= 0。
    crossing = fc.min_clearance([(0.0, y / 10.0, 0.0) for y in range(0, 41)])
    assert crossing[0] == "obstacle_mid" and crossing[1] == 0.0 and crossing[2] <= 0.0


def test_max_sample_gap():
    assert fc.max_sample_gap_s([]) == math.inf
    assert fc.max_sample_gap_s([1.0]) == math.inf
    assert fc.max_sample_gap_s([0.0, 0.02, 0.04, 0.30, 0.32]) == pytest.approx(0.26)


@pytest.mark.parametrize("stamps", [
    [1.0, 1.0],
    [1.0, 1.02, 1.02, 1.04],
    [1.0, 0.9],
    [1.0, math.nan, 1.04],
    [1.0, math.inf],
])
def test_invalid_measurement_times_cannot_look_like_dense_coverage(stamps):
    assert fc.max_sample_gap_s(stamps) == math.inf
