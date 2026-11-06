"""Native Nav2/terrain type, algorithm and structural contracts.

Ordinary known values are not gated by entry-specific tuning permission. The
legacy REGISTRY remains descriptive for existing query consumers; it is not the
admission allowlist. Installed declaration metadata also covers optional keys.
"""
import math

NAV_ENTRIES = frozenset({"first_trial/navigation", "simulation", "production_sim"})
TERRAIN_ENTRIES = frozenset({"first_trial/mapping", "first_trial/navigation",
                             "simulation", "production_sim"})
ALL_ENTRIES = frozenset({"first_trial/navigation", "first_trial/mapping",
                         "standalone_frame", "simulation", "production_sim"})

REGISTRY = {}


def _register(node, parameter, category, entries, role, *, check=None, note=""):
    key = (node, parameter)
    if key in REGISTRY:
        raise ValueError("Duplicate registry key: " + repr(key))
    REGISTRY[key] = dict(category=category, entries=frozenset(entries), role=role,
                         check=check, note=note)


def _finite(value, label):
    if type(value) not in (int, float) or isinstance(value, bool) or not math.isfinite(value):
        raise ValueError(f"{label}: expected a finite number, got {value!r}")
    return value


def FINITE(value, label):
    _finite(value, label)


def _contract(minimum=0.0, *, exclusive=False, maximum=None):
    def check(value, label):
        _finite(value, label)
        if exclusive:
            if value <= minimum:
                raise ValueError(f"{label}: must be > {minimum}, got {value!r}")
        elif value < minimum:
            raise ValueError(f"{label}: must be >= {minimum}, got {value!r}")
        if maximum is not None and value > maximum:
            raise ValueError(f"{label}: must be <= {maximum}, got {value!r}")
    return check


POSITIVE = _contract(0.0, exclusive=True)
NON_NEGATIVE = _contract(0.0)
UNIT_INTERVAL = _contract(0.0, maximum=1.0)

# --- controller: MPPI sampling and enabled-critic weights (navigation entries).
_register("controller_server", "FollowPath.temperature", "tunable", NAV_ENTRIES, "controller",
          check=POSITIVE, note="finite > 0; sampling temperature, not a speed limit")
_register("controller_server", "FollowPath.gamma", "tunable", NAV_ENTRIES, "controller",
          check=NON_NEGATIVE, note="finite >= 0; trajectory cost discount")
for _critic in ("ConstraintCritic", "GoalCritic", "PathAlignCritic", "PathFollowCritic"):
    _register("controller_server", f"FollowPath.{_critic}.cost_weight", "tunable",
              NAV_ENTRIES, "controller", check=NON_NEGATIVE,
              note="finite >= 0; only critics listed in FollowPath.critics are read")
for _weight in ("repulsion_weight", "critical_weight"):
    _register("controller_server", f"FollowPath.ObstaclesCritic.{_weight}", "tunable",
              NAV_ENTRIES, "controller", check=NON_NEGATIVE,
              note="finite >= 0; separate from costmap inflation scales")
# Counts remain ordinary data. Their C++ representation and optimizer
# relationships are checked below, not against historical batch-size limits.

# --- costmaps: inflation decay and obstacle windows (navigation entries).
for _costmap in ("local_costmap/local_costmap", "global_costmap/global_costmap"):
    _register(_costmap, "inflation_layer.cost_scaling_factor", "tunable", NAV_ENTRIES,
              "controller" if "local" in _costmap else "planner",
              check=POSITIVE, note="finite > 0; decay scale, not the collision radius")
    _register(_costmap, "inflation_layer.inflation_radius", "tunable", NAV_ENTRIES,
              "controller" if "local" in _costmap else "planner",
              check=NON_NEGATIVE,
              note="finite >= 0; source value, the explicit-radius rewrite still derives "
                   "max(source, robot_radius + padding)")
    _register(_costmap, "intensity_voxel_layer.min_obstacle_intensity", "tunable",
              NAV_ENTRIES, "controller" if "local" in _costmap else "planner",
              check=NON_NEGATIVE, note="finite >= 0; relative ground height window, keep min <= max")
    _register(_costmap, "intensity_voxel_layer.max_obstacle_intensity", "tunable",
              NAV_ENTRIES, "controller" if "local" in _costmap else "planner",
              check=NON_NEGATIVE, note="finite >= 0; relative ground height window, keep min <= max")
    _source = "terrain_map" if "local" in _costmap else "terrain_map_ext"
    _register(_costmap, f"intensity_voxel_layer.{_source}.obstacle_max_range", "tunable",
              NAV_ENTRIES, "controller" if "local" in _costmap else "planner",
              check=POSITIVE, note="finite > 0; keep obstacle_min_range <= obstacle_max_range")
    _register(_costmap, f"intensity_voxel_layer.{_source}.obstacle_min_range", "tunable",
              NAV_ENTRIES, "controller" if "local" in _costmap else "planner",
              check=NON_NEGATIVE, note="finite >= 0; keep obstacle_min_range <= obstacle_max_range")

# --- terrain: voxel/decay and elevation thresholds (terrain entries).
_register("terrain_analysis", "scanVoxelSize", "tunable", TERRAIN_ENTRIES, "terrain",
          check=POSITIVE, note="finite > 0; near-field voxel size, not the navigation resolution")
_register("terrain_analysis", "decayTime", "tunable", TERRAIN_ENTRIES, "terrain",
          check=NON_NEGATIVE, note="finite >= 0; not a strict per-point TTL")
_register("terrain_analysis", "vehicleHeight", "tunable", TERRAIN_ENTRIES, "terrain",
          check=FINITE, note="finite; keep minRelZ <= maxRelZ")
_register("terrain_analysis", "minRelZ", "tunable", TERRAIN_ENTRIES, "terrain",
          check=FINITE, note="finite; keep minRelZ <= maxRelZ")
_register("terrain_analysis", "maxRelZ", "tunable", TERRAIN_ENTRIES, "terrain",
          check=FINITE, note="finite; keep minRelZ <= maxRelZ")
_register("terrain_analysis", "quantileZ", "tunable", TERRAIN_ENTRIES, "terrain",
          check=UNIT_INTERVAL, note="within [0, 1]")
_register("terrain_analysis_ext", "scanVoxelSize", "tunable", TERRAIN_ENTRIES, "terrain_ext",
          check=POSITIVE, note="finite > 0; far-field voxel size, independent of the near field")
_register("terrain_analysis_ext", "decayTime", "tunable", TERRAIN_ENTRIES, "terrain_ext",
          check=NON_NEGATIVE, note="finite >= 0")
_register("terrain_analysis_ext", "vehicleHeight", "tunable", TERRAIN_ENTRIES, "terrain_ext",
          check=FINITE, note="finite; keep lowerBoundZ <= upperBoundZ")
_register("terrain_analysis_ext", "quantileZ", "tunable", TERRAIN_ENTRIES, "terrain_ext",
          check=UNIT_INTERVAL, note="within [0, 1]")
_register("terrain_analysis_ext", "lowerBoundZ", "tunable", TERRAIN_ENTRIES, "terrain_ext",
          check=FINITE, note="finite; keep lowerBoundZ <= upperBoundZ")
_register("terrain_analysis_ext", "upperBoundZ", "tunable", TERRAIN_ENTRIES, "terrain_ext",
          check=FINITE, note="finite; keep lowerBoundZ <= upperBoundZ")

# --- entry-derived values: an explicit source may carry them only with the
#     same value the entry derivation produces; conflicts must not be masked.
_USE_SIM_TIME_NODES = (("controller_server", "controller"), ("planner_server", "planner"),
                       ("bt_navigator", "bt"), ("behavior_server", "behavior"),
                       ("smoother_server", "smoother"), ("waypoint_follower", "waypoint"),
                       ("amcl", "amcl"), ("loam_interface", "loam"),
                       ("terrain_analysis", "terrain"), ("terrain_analysis_ext", "terrain_ext"),
                       ("local_costmap/local_costmap", "controller"),
                       ("global_costmap/global_costmap", "planner"))
_FIRST_TRIAL = frozenset({"first_trial/navigation"})
for _node, _role in _USE_SIM_TIME_NODES:
    _register(_node, "use_sim_time", "derived", ALL_ENTRIES, _role,
              note="clock is derived from the entry request")
for _costmap in ("local_costmap/local_costmap", "global_costmap/global_costmap"):
    _register(_costmap, "robot_radius", "derived", ALL_ENTRIES,
              "controller" if "local" in _costmap else "planner",
              note="derived from the explicit entry radius; same value accepted, conflicts rejected")
for _parameter in ("FollowPath.vx_max", "FollowPath.vx_min", "FollowPath.vy_max",
                   "FollowPath.wz_max", "goal_checker_plugins",
                   "xy_only_goal_checker.plugin", "xy_only_goal_checker.xy_goal_tolerance",
                   "xy_only_goal_checker.yaw_goal_tolerance", "xy_only_goal_checker.stateful",
                   "progress_checker.required_movement_radius",
                   "progress_checker.movement_time_allowance"):
    _register("controller_server", _parameter, "derived", _FIRST_TRIAL, "controller",
              note="first-trial XY-only validation derives from tuning; conflicts rejected")


def flatten_document(document, label):
    """(node path, flat parameter) -> value for one ROS parameter document."""
    result = {}

    def walk(node_path, mapping):
        if not isinstance(mapping, dict):
            raise ValueError(f"{label}: expected a mapping at {node_path}")
        for key, value in mapping.items():
            if not isinstance(key, str) or not key:
                raise ValueError(f"{label}: invalid key at {node_path}")
            path = f"{node_path}/{key}" if node_path else key
            if isinstance(value, dict) and "ros__parameters" not in value:
                walk(path, value)
            elif isinstance(value, dict) and set(value) == {"ros__parameters"}:
                for name, item in _flatten_parameters(value["ros__parameters"], label):
                    result[(path, name)] = item
            else:
                raise ValueError(f"{label}: expected node parameters at {path}")

    walk("", document)
    return result


def _flatten_parameters(mapping, label, prefix=""):
    if not isinstance(mapping, dict):
        raise ValueError(f"{label}: ros__parameters must be a mapping")
    for key, value in mapping.items():
        name = f"{prefix}{key}"
        if isinstance(value, dict):
            yield from _flatten_parameters(value, label, name + ".")
        else:
            yield name, value


def _same(left, right):
    if type(left) is not type(right):
        return False
    if isinstance(left, list):
        return len(left) == len(right) and all(_same(a, b) for a, b in zip(left, right))
    return left == right


def _ordered(flat, node, lower, upper, label):
    low, high = flat.get((node, lower)), flat.get((node, upper))
    if low is None or high is None:
        return
    if type(low) not in (int, float) or type(high) not in (int, float):
        return
    if isinstance(low, bool) or isinstance(high, bool):
        return
    if low > high:
        raise ValueError(f"{label}: {node}.{lower} ({low!r}) > {node}.{upper} ({high!r})")


def validate_combinations(document, label):
    """Cross-field rules on the finally expanded navigation document."""
    flat = flatten_document(document, label)
    from .mppi_contract import PLUGIN, validate_controller
    controller = {name: value for (node, name), value in flat.items() if node == 'controller_server'}
    if controller.get('FollowPath.plugin') == PLUGIN:
        validate_controller(controller)
    for costmap in ("local_costmap/local_costmap", "global_costmap/global_costmap"):
        _ordered(flat, costmap, "intensity_voxel_layer.min_obstacle_intensity",
                 "intensity_voxel_layer.max_obstacle_intensity", label)
        source = "terrain_map" if "local" in costmap else "terrain_map_ext"
        _ordered(flat, costmap,
                 f"intensity_voxel_layer.{source}.obstacle_min_range",
                 f"intensity_voxel_layer.{source}.obstacle_max_range", label)
        for plugin in ('obstacle_layer', 'intensity_voxel_layer'):
            _ordered(flat, costmap, plugin + '.min_obstacle_height',
                     plugin + '.max_obstacle_height', label)
    if controller.get('FollowPath.ObstaclesCritic.consider_footprint') is True:
        footprint = flat.get(('local_costmap/local_costmap', 'footprint'))
        if not footprint or footprint == '[]':
            raise ValueError('FollowPath.ObstaclesCritic.consider_footprint: '
                             'requires an explicit local costmap footprint, not a radius')
    _ordered(flat, "terrain_analysis", "minRelZ", "maxRelZ", label)
    _ordered(flat, "terrain_analysis_ext", "lowerBoundZ", "upperBoundZ", label)


def derived_values(entry, request, tuning):
    """Finally derived values for the registry's derived class.

    Derived keys are owned by the entry request and tuning; an explicit source
    may carry them only with the exact value produced here.
    """
    from .navigation import validation_parameters
    from .ros_yaml import flatten

    values = {}
    sim = entry in ("simulation", "production_sim")
    for node, _role in _USE_SIM_TIME_NODES:
        values[(node, "use_sim_time")] = sim
    radius = request.get("robot_radius")
    if radius is not None:
        for costmap in ("local_costmap/local_costmap", "global_costmap/global_costmap"):
            values[(costmap, "robot_radius")] = float(radius)
    if request.get("legacy_validation") and entry == "first_trial/navigation":
        overlay = flatten(validation_parameters(tuning)["controller_server"]["ros__parameters"])
        for key, value in overlay.items():
            values[("controller_server", key)] = value
    return values


def validate_external(entry, external_documents, factory_documents, merged_document, derived=None):
    """Validate explicit native fragments against the registry.

    external_documents / factory_documents: {fragment name: ROS document}.
    merged_document: the merged navigation document (the combined-check basis).
    derived: {node path, parameter -> value} from derived_values().
    Raises ValueError with role/node/parameter context on any violation.
    """
    validate_external_fragments(entry, external_documents, factory_documents, derived)
    validate_combinations(merged_document, "explicit native sources")


def validate_external_fragments(entry, external_documents, factory_documents, derived=None):
    """Fragment-level checks before any resource substitution or materialization.

    Unknown fragments/parameters, unregistered changes, tunable contracts and
    fragment completeness are enforced here; derived-key conflicts are checked
    when derived values are available (derived=None defers them to the caller's
    full validate_external pass).
    """
    from . import native_contracts
    derived = derived or {}
    for fragment, external in external_documents.items():
        if fragment not in factory_documents:
            raise ValueError(f"{fragment}: unknown fragment; no installed component")
        factory_leaves = flatten_document(factory_documents[fragment], fragment)
        external_leaves = flatten_document(external, fragment)
        by_node = {}
        for (node, parameter), value in factory_leaves.items():
            by_node.setdefault(node, {})[parameter] = value
        for (node, parameter), value in external_leaves.items():
            if node not in by_node:
                raise ValueError(f"{fragment}: unknown node {node}")
            native_contracts.validate(node, parameter, value, by_node[node], derived={
                key: v for (owner, key), v in derived.items() if owner == node})
            rule = REGISTRY.get((node, parameter))
            if rule and rule['category'] == 'tunable':
                rule['check'](value, f'{fragment}: {node}.{parameter}')
            if parameter in ('use_sim_time', 'robot_radius') and (node, parameter) in derived:
                if not _same(value, factory_leaves.get((node, parameter))) and not _same(value, derived[(node, parameter)]):
                    raise ValueError(f'{fragment}: {node}.{parameter}: entry-derived conflict')
        missing = factory_leaves.keys() - external_leaves.keys()
        if missing:
            raise ValueError(f'{fragment}: missing native fields: {sorted(missing)}')
