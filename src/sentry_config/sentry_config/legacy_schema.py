"""Contracts for migrated tuning keys. Values live ONLY in config/tuning.yaml.

Bounds here follow node input contracts, not a claim of physically safe settings.
TF ownership, topic wiring, serial mode and startup-inhibit are deliberately not tunables here.
"""
from dataclasses import dataclass
import math


@dataclass(frozen=True)
class Spec:
    kind: type
    unit: str
    targets: tuple
    minimum: float = 0.0
    maximum: float | None = None
    exclusive_min: bool = False
    choices: tuple = ()
    required: bool = True
    note: str = ""
    effect: str = "restart_node; runtime set rejected"

    def metadata(self):
        return dict(type=self.kind.__name__, unit=self.unit, targets=list(self.targets),
                    minimum=self.minimum, maximum=self.maximum, exclusive_min=self.exclusive_min,
                    choices=list(self.choices), required=self.required,
                    effect=self.effect, note=self.note)


# A logical key may feed several consumers; identical ROS names do not imply shared semantics.
BINDINGS = {
    "adapter": {
        "cmd_vel_timeout_s": "execution.command_timeout_s",
        **{name: "execution.adapter." + name for name in
           ("spin_timeout_s", "tf_timeout_s", "publish_rate_hz")},
    },
    "gate": {
        "cmd_vel_timeout_s": "execution.command_timeout_s",
        **{name: "execution.gate." + name for name in
           ("health_timeout_s", "terrain_timeout_s", "recovery_hold_s", "publish_rate_hz",
            "max_planar_speed_mps", "max_angular_speed_radps")},
    },
    "bridge": {
        "cmd_vel_timeout_s": "execution.command_timeout_s",
        **{name: "execution.bridge." + name for name in
           ("baudrate", "status_rate_hz", "gimbal_rate_hz", "chassis_tx_rate_hz",
            "gimbal_tx_rate_hz", "decision_tx_rate_hz", "gimbal_cmd_timeout_s",
            "decision_timeout_s", "uplink_timeout_s", "shoot_state_timeout_s")},
    },
    "pose_adapter": {name: "localization.pose_adapter." + name for name in
                     ("divergence_max_speed_mps", "divergence_speed_hits",
                      "divergence_max_abs_z_m", "divergence_max_range_m", "divergence_latch")},
    "gicp": {name: "localization.gicp." + name for name in
             ("num_threads", "num_neighbors", "global_leaf_size", "registered_leaf_size",
              "max_dist_sq", "max_correction_translation", "max_correction_rotation",
              "registration_timeout", "registration_rate_hz", "transform_publish_rate_hz",
              "max_iterations")},
}
NODE_NAMES = dict(adapter="cmd_vel_adapter", gate="safety_gate", bridge="sentry_bridge",
                  pose_adapter="pose_adapter", gicp="small_gicp_relocalization")


def targets(key):
    return tuple(f"/{NODE_NAMES[group]}:{parameter}" for group, parameters in BINDINGS.items()
                 for parameter, logical_key in parameters.items() if logical_key == key)


SPECS = {}


def add(key, kind=float, unit="s", **kwargs):
    if kind is int:
        # Migrated integer consumers store C++ int, narrower than the ROS int64 wire type.
        kwargs.setdefault("maximum", 2**31 - 1)
    SPECS[key] = Spec(kind=kind, unit=unit, targets=targets(key), **kwargs)


add("execution.command_timeout_s", note="competition/first_trial: all three stages; "
    "standalone_frame applies only to adapter/gate, bridge uses competition defaults.")
for name in ("spin_timeout_s", "tf_timeout_s"):
    add("execution.adapter." + name)
add("execution.adapter.publish_rate_hz", unit="Hz", exclusive_min=True)
for name in ("health_timeout_s", "recovery_hold_s"):
    add("execution.gate." + name)
add("execution.gate.terrain_timeout_s", exclusive_min=True)
add("execution.gate.publish_rate_hz", unit="Hz", exclusive_min=True)
for name, unit in (("max_planar_speed_mps", "m/s"), ("max_angular_speed_radps", "rad/s")):
    add("execution.gate." + name, unit=unit, minimum=-1.0,
        note="Only -1 disables this extra limit; 0 prohibits motion. Planar limit is a norm.")
add("execution.bridge.baudrate", kind=int, unit="baud", exclusive_min=True,
    choices=(9600, 19200, 38400, 57600, 115200, 230400, 460800, 921600))
for name in BINDINGS["bridge"]:
    if name in ("baudrate", "cmd_vel_timeout_s"):
        continue
    add("execution.bridge." + name, unit="Hz" if name.endswith("_hz") else "s",
        exclusive_min=name.endswith("_hz"))
for name, unit in (("divergence_max_speed_mps", "m/s"), ("divergence_max_abs_z_m", "m"),
                   ("divergence_max_range_m", "m")):
    add("localization.pose_adapter." + name, unit=unit, note="0 disables this divergence test.")
add("localization.pose_adapter.divergence_speed_hits", kind=int, unit="frames", minimum=1)
add("localization.pose_adapter.divergence_latch", kind=bool, unit="bool")
for name, minimum in (("num_threads", 1), ("num_neighbors", 3), ("max_iterations", 1)):
    add("localization.gicp." + name, kind=int, unit="count", minimum=minimum,
        note="Active only in relocalization mode; first-trial remains lio_only.")
for name, unit in (("global_leaf_size", "m"), ("registered_leaf_size", "m"),
                   ("max_dist_sq", "m^2"), ("max_correction_translation", "m"),
                   ("max_correction_rotation", "rad"), ("registration_timeout", "s"),
                   ("registration_rate_hz", "Hz"), ("transform_publish_rate_hz", "Hz")):
    add("localization.gicp." + name, unit=unit, exclusive_min=True,
        note="Active only in relocalization mode; freshness budget is not a localization accuracy claim.")
SPECS["navigation.inflation_padding_m"] = Spec(
    float, "m", ("/local_costmap/local_costmap:inflation_layer.inflation_radius",
                 "/global_costmap/global_costmap:inflation_layer.inflation_radius"),
    note="Only with explicit robot_radius: max(existing inflation_radius, robot_radius + padding). "
         "Does not change self-filter radius or MPPI critic inflation settings.",
    effect="restart_stack (launch derivation)")
for name, unit, ros_targets in (
    ("controller_axis_speed_mps", "m/s", ("FollowPath.vx_max", "FollowPath.vx_min = -value", "FollowPath.vy_max")),
    ("angular_speed_radps", "rad/s", ("FollowPath.wz_max",)),
    ("xy_goal_tolerance_m", "m", ("xy_only_goal_checker.xy_goal_tolerance",)),
    ("yaw_goal_tolerance_rad", "rad", ("xy_only_goal_checker.yaw_goal_tolerance",)),
    ("progress_radius_m", "m", ("progress_checker.required_movement_radius",)),
    ("progress_timeout_s", "s", ("progress_checker.movement_time_allowance",)),
):
    SPECS["navigation.validation." + name] = Spec(
        float, unit, tuple("/controller_server:" + target for target in ros_targets),
        required=False, note="Only legacy_nav_validation=true; regenerate the validation YAML. "
        "Per-axis speed differs from gate norm limit; diagonal clipping is intentional.",
        effect="generate + rebuild + restart_stack (Nav2 plugin hot-update support not certified)")


def validate_value(key, value):
    if key not in SPECS:
        raise ValueError(f"Unknown tuning key: {key}")
    spec = SPECS[key]
    if type(value) is not spec.kind:
        raise ValueError(f"{key}: expected {spec.kind.__name__}, got {type(value).__name__} ({value!r})")
    if spec.kind is not bool:
        if spec.maximum is not None and value > spec.maximum:
            raise ValueError(f"{key}: must be <= {spec.maximum}")
        if value < spec.minimum or (spec.exclusive_min and value == spec.minimum):
            raise ValueError(f"{key}: must be {'>' if spec.exclusive_min else '>='} {spec.minimum}")
        if not math.isfinite(value):
            raise ValueError(f"{key}: must be finite")
    if spec.choices and value not in spec.choices:
        raise ValueError(f"{key}: expected one of {spec.choices}")
    if key.startswith("execution.gate.max_") and value < 0.0 and value != -1.0:
        raise ValueError(f"{key}: only -1 or a non-negative limit is valid")
    # Timer periods use integer nanoseconds. Avoid zero or overflowing periods before ROS starts.
    if key.endswith("_hz") and not 1.0 <= 1e9 / value < 2**63:
        raise ValueError(f"{key}: timer period is not representable as positive int64 nanoseconds")
    return value


def parse_text(key, text):
    """Parse explicit CLI/launch overrides using the SAME type and bounds as YAML."""
    if key not in SPECS:
        raise ValueError(f"Unknown tuning key: {key}")
    kind = SPECS[key].kind
    try:
        if kind is bool:
            if text.lower() not in ("true", "false", "1", "0"):
                raise ValueError("expected true/false/1/0")
            value = text.lower() in ("true", "1")
        else:
            value = kind(text)
    except (TypeError, ValueError, OverflowError) as error:
        raise ValueError(f"{key}: invalid {kind.__name__} override {text!r}") from error
    return validate_value(key, value)


def validate_combination(values):
    for key, value in values.items():
        validate_value(key, value)
    missing = [key for key, spec in SPECS.items() if spec.required and key not in values]
    if missing:
        raise ValueError("Missing tuning keys: " + ", ".join(missing))
    validation_keys = {key for key in SPECS if key.startswith("navigation.validation.")}
    present = validation_keys & values.keys()
    if present:
        if present != validation_keys:
            raise ValueError("Incomplete navigation.validation profile")
        axis = values["navigation.validation.controller_axis_speed_mps"]
        planar = values["execution.gate.max_planar_speed_mps"]
        if planar < 0.0 or axis > planar:
            raise ValueError("Validation controller axis speed must not exceed the enabled gate norm limit")
        if (values["navigation.validation.angular_speed_radps"] != 0.0 or
                values["execution.gate.max_angular_speed_radps"] != 0.0):
            raise ValueError("XY-only validation requires zero Nav2 angular speed and zero permitted spin")
        if values["navigation.validation.yaw_goal_tolerance_rad"] <= math.pi:
            raise ValueError("XY-only validation requires yaw_goal_tolerance_rad > pi")
