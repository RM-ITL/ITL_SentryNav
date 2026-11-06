"""Existing Nav2 generation/launch rules with explicit, shared tuning inputs."""
import math

from .core import resolve

VALIDATION_OUTPUT = "src/sisyphus_nav/config/nav2_legacy_validation_overrides.yaml"


def select_nav_profile(static_map, simulation, terrain):
    if static_map:
        return 'nav2_params_terrain_static.yaml'
    if simulation:
        return 'nav2_params_simulation.yaml'
    return 'nav2_params_terrain.yaml' if terrain else 'nav2_params.yaml'


def self_filter_config(profile, mount):
    if profile in ('chassis_520','chassis_520_near'):
        if mount!='inverted_520':raise ValueError('Chassis self filters require inverted_520')
        return 'self_filter_'+profile+'.yaml'
    if profile not in ('off','configured'):raise ValueError('Unknown self filter')
    return None


def validation_parameters(config):
    values = config.values
    prefix = "navigation.validation."
    axis = values[prefix + "controller_axis_speed_mps"]
    return {"controller_server": {"ros__parameters": {
        "progress_checker": {
            "required_movement_radius": values[prefix + "progress_radius_m"],
            "movement_time_allowance": values[prefix + "progress_timeout_s"],
        },
        "goal_checker_plugins": ["xy_only_goal_checker"],
        "xy_only_goal_checker": {
            "plugin": "nav2_controller::SimpleGoalChecker",
            "xy_goal_tolerance": values[prefix + "xy_goal_tolerance_m"],
            "yaw_goal_tolerance": values[prefix + "yaw_goal_tolerance_rad"],
            "stateful": True,
        },
        "FollowPath": {
            "vx_max": axis, "vx_min": -axis, "vy_max": axis,
            "wz_max": values[prefix + "angular_speed_radps"],
        },
    }}}


def validated_radius(raw_radius):
    try:
        radius = float(raw_radius)
        if not math.isfinite(radius) or radius <= 0.0:
            raise ValueError()
    except (TypeError, ValueError, OverflowError) as error:
        raise RuntimeError("robot_radius 必须为空或有限正数，单位为米") from error
    return radius


def radius_rewrites(document, raw_radius, config=None):
    """Return ROS rewrites plus a trace; does not mutate the input or shrink inflation."""
    radius = validated_radius(raw_radius)
    config = config if config is not None else resolve()
    key = "navigation.inflation_padding_m"
    padding = config.values[key]
    rewrites, trace = {}, {}
    for costmap in ("local_costmap", "global_costmap"):
        try:
            parameters = document[costmap][costmap]["ros__parameters"]
            footprint = parameters.get("footprint", "")
            if footprint not in ("", "[]", []):
                raise ValueError("存在多边形 footprint，robot_radius 不会决定实际轮廓")
            raw_inflation = parameters["inflation_layer"]["inflation_radius"]
            if isinstance(raw_inflation, bool):
                raise ValueError("inflation_radius 非法")
            inflation = float(raw_inflation)
            if not math.isfinite(inflation) or inflation < 0.0:
                raise ValueError("inflation_radius 非法")
            result = max(inflation, radius + padding)
            if not math.isfinite(result):
                raise ValueError("derived inflation_radius 非有限")
        except (KeyError, TypeError, ValueError, OverflowError) as error:
            raise RuntimeError(f"{costmap} 无法应用圆形包络覆盖：{error}") from error
        prefix = f"{costmap}.{costmap}.ros__parameters."
        rewrites[prefix + "robot_radius"] = str(radius)
        rewrites[prefix + "inflation_layer.inflation_radius"] = str(result)
        trace[costmap] = dict(robot_radius=radius, source_inflation_radius=inflation,
                              padding=config.explain(key), inflation_radius=result,
                              rule="max(source_inflation_radius, robot_radius + inflation_padding_m)")
    return rewrites, trace
