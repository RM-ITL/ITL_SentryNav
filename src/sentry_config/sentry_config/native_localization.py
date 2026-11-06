"""Native localization declarations and cold-start type/algorithm validation.

No factory-value approval or three-knob allowlist. Slot identity and structural
wiring remain explicit; ordinary known values use the installed type catalog.
"""
from .native_registry import NON_NEGATIVE, POSITIVE

# Registered slots: slot name -> role. A slot is one parameter file under
# src/sentry_localization/config; the entry that loads it names the slot so the
# file is validated against its installed factory copy.
SLOTS = {
    "point_lio": "lio",
    "self_filter": "filter",
    "slam_toolbox": "mapping",
    "mapping_projection": "mapping",
}
LIO_ENTRIES = frozenset({"first_trial/navigation", "first_trial/mapping",
                         "simulation", "production_sim"})

REGISTRY = {}


def _register(slot, parameter, category, entries, *, check=None, note=""):
    if slot not in SLOTS:
        raise ValueError("Unregistered localization slot: " + repr(slot))
    key = (slot, parameter)
    if key in REGISTRY:
        raise ValueError("Duplicate registry key: " + repr(key))
    REGISTRY[key] = dict(category=category, entries=frozenset(entries), role=SLOTS[slot],
                         check=check, note=note)


# Historical descriptive subset and verified read-only effects. Admission uses
# the installed declaration/type contracts for all supported ordinary fields.
_register("point_lio", "filter_size_surf", "tunable", LIO_ENTRIES, check=POSITIVE,
          note="finite > 0; surface voxel size in metres, -0.5 and 0 are rejected")
_register("point_lio", "filter_size_map", "tunable", LIO_ENTRIES, check=POSITIVE,
          note="finite > 0; map voxel size in metres")
_register("point_lio", "preprocess.blind", "tunable", LIO_ENTRIES, check=NON_NEGATIVE,
          note="finite >= 0; near-field blind radius in metres")


# 全部登记项都是构造期参数：Point-LIO 节点以 read_only 描述符声明，运行 set
# 明确拒绝；冷启动（新计划 / 显式源替换）覆盖照常生效。
EFFECT = "restart_node; runtime set rejected"


def read_only_effects(slot):
    """该槽已登记（= 节点已声明 read_only）的参数 -> effect 文案。"""
    return {parameter: EFFECT for (registered_slot, parameter) in REGISTRY
            if registered_slot == slot}


def _same(left, right):
    if type(left) is not type(right):
        return False
    if isinstance(left, list):
        return len(left) == len(right) and all(_same(a, b) for a, b in zip(left, right))
    return left == right


def _flat(document, label):
    """Single-selector parsed ROS document -> (selector, {parameter: value})."""
    if not isinstance(document, dict) or len(document) != 1:
        raise ValueError(f"{label}: expected exactly one node selector")
    selector, parameters = next(iter(document.items()))
    if not isinstance(parameters, dict):
        raise ValueError(f"{label}: expected flattened parameters at {selector}")
    return selector, parameters


def validate_external(entry, slot, external_document, factory_document):
    """Validate one declared localization source against its installed factory copy.

    external_document / factory_document are parsed documents ({selector: flat
    parameters}). Raises ValueError with slot/parameter context on any violation:
    unknown slot, selector mismatch, unknown or dropped keys, structural conflicts
    and consumer representation/algorithm constraints.
    """
    if slot not in SLOTS:
        raise ValueError(f"unknown localization slot {slot!r}; "
                         f"registered slots are {sorted(SLOTS)}")
    role = SLOTS[slot]
    external_selector, external = _flat(external_document, slot)
    factory_selector, factory = _flat(factory_document, slot)
    if external_selector != factory_selector:
        raise ValueError(f"{slot} ({role}): selector {external_selector!r} must match the "
                         f"factory selector {factory_selector!r}")
    from .native_contracts import validate
    node = {'point_lio': 'point_lio', 'self_filter': 'point_lio',
            'slam_toolbox': 'slam_toolbox', 'mapping_projection': 'mapping_pointcloud_to_laserscan'}[slot]
    for parameter, value in external.items():
        validate(node, parameter, value, factory)
    missing = factory.keys() - external.keys()
    if missing:
        raise ValueError(f'{slot}: missing native fields: {sorted(missing)}')
    validate_parameters(slot, external)


def validate_parameters(slot, parameters):
    """Relationships after all entry overrides; no work-point approval limits."""
    if slot == 'point_lio':
        from .native_contracts import validate
        for name, value in parameters.items():
            # Types/known declarations were checked on the complete source.
            # Repeat consumer constraints on final values, including entry rewrites.
            validate('point_lio', name, value, {name: value})
        if parameters.get('preprocess.self_filter_enable') and not (
                parameters.get('preprocess.self_filter_boxes') or
                parameters.get('preprocess.self_filter_cylinders')):
            raise ValueError('point_lio: enabled self filter needs a box or cylinder')
    if slot == 'mapping_projection':
        from .mppi_contract import validate_float32
        for low, high in (('min_height', 'max_height'), ('min_intensity', 'max_intensity'),
                          ('range_min', 'range_max'), ('angle_min', 'angle_max')):
            if low in parameters and high in parameters and parameters[low] > parameters[high]:
                raise ValueError(f'mapping_projection.{low}: must not exceed {high}')
        if 'range_min' in parameters and parameters['range_min'] < 0:
            raise ValueError('mapping_projection.range_min: distance must be non-negative')
        narrowed = {key: validate_float32('mapping_projection.' + key, parameters[key],
                                         consumer='LaserScan')
                    for key in ('angle_min', 'angle_max', 'angle_increment', 'scan_time',
                                'range_min', 'range_max') if key in parameters}
        if {'angle_min', 'angle_max', 'angle_increment'} <= narrowed.keys():
            import math
            span = narrowed['angle_max'] - narrowed['angle_min']
            increment = narrowed['angle_increment']
            if span <= 0 or increment <= 0:
                raise ValueError('mapping_projection.angle_min/angle_max/angle_increment: empty scan')
            span = validate_float32('mapping_projection.angle_span', span, consumer='LaserScan')
            ratio = validate_float32('mapping_projection.ray_count', span / increment,
                                     consumer='LaserScan')
            count = math.ceil(ratio)
            if not 1 <= count <= 2**31 - 1:
                raise ValueError('mapping_projection.angle_increment: scan index exceeds signed C++ int')
