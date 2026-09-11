import importlib.util
from pathlib import Path

import numpy as np
import pytest


def _load_verifier_module():
    path = Path(__file__).parent / "verify_terrain_geometry.py"
    spec = importlib.util.spec_from_file_location("verify_terrain_geometry", path)
    module = importlib.util.module_from_spec(spec)
    assert spec.loader is not None
    spec.loader.exec_module(module)
    return module


def test_derives_spawn_world_to_odom_translation():
    module = _load_verifier_module()
    transform = module._derive_odom_from_world(
        (0.0, 0.0, 0.0),
        (-0.011, -0.15488, 0.0),
    )
    assert transform == pytest.approx((0.0, -0.011, -0.15488))


def test_recovers_nonzero_yaw_transform_after_robot_moves():
    module = _load_verifier_module()
    expected = (-0.23, -0.11, 0.31)
    robot_in_world = (2.4, -1.2, 0.67)
    odom_x, odom_y = module._transform_xy(
        robot_in_world[0], robot_in_world[1], expected
    )
    robot_in_odom = (odom_x, odom_y, robot_in_world[2] + expected[0])

    actual = module._derive_odom_from_world(robot_in_world, robot_in_odom)
    assert actual == pytest.approx(expected)


def test_world_odom_round_trip_preserves_points():
    module = _load_verifier_module()
    odom_from_world = (0.37, -0.2, 0.4)
    inverse = module._invert_transform(odom_from_world)
    world_x = np.array([0.0, 2.0, -2.5])
    world_y = np.array([0.0, 1.6, 0.7])
    odom_x, odom_y = module._transform_xy(world_x, world_y, odom_from_world)
    recovered_x, recovered_y = module._transform_xy(odom_x, odom_y, inverse)

    assert recovered_x == pytest.approx(world_x)
    assert recovered_y == pytest.approx(world_y)


def test_room_wall_is_known_footprint_after_robot_moves():
    module = _load_verifier_module()
    world_x = np.array([7.90, 2.0, 7.4])
    world_y = np.array([3.2, 1.6, 8.0])

    positive_x_wall = module._inside_footprint(
        world_x, world_y, *module.ROOM_WALLS_IN_WORLD[0][1:]
    )
    assert positive_x_wall.tolist() == [True, False, False]
