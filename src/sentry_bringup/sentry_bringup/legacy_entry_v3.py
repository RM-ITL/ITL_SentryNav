"""Frozen entry@3 semantics, 2026-10-23. History only; never compile new plans here."""
import math
import re
from sentry_config import legacy_layout as layout
from sentry_config.resources import resource_payloads
from . import entry_contracts, legacy_readiness_policy as readiness_policy
from .entry_contracts import (
    V1_ENTRIES as ENTRIES, V1_NAV as NAV, V1_TERRAIN as TERRAIN, V1_BASE as BASE,
    V1_ROLES as ROLES, V1_LIFECYCLE as LIFECYCLE,
    v1_role_set as role_set, v1_expected_remaps as expected_remaps,
    v1_inactive_parameters as inactive_parameters, v1_default_contracts as default_contracts,
    v1_stage_of as stage_of,
)

MODULES = (
    "sentry_config",
    "sentry_config.core",
    "sentry_config.schema",
    "sentry_config.data",
    "sentry_config.execution",
    "sentry_config.components",
    "sentry_config.layout",
    "sentry_config.localizationgen",
    "sentry_config.navigation",
    "sentry_config.nav2gen",
    "sentry_config.plan",
    "sentry_config.resources",
    "sentry_config.ros_yaml",
    "sentry_config.map_validation",
    "sentry_bringup",
    "sentry_bringup.entry",
    "sentry_bringup.execution_plan",
    "sentry_bringup.readiness_policy",
    "sentry_bringup.health_state_contract",
    "sentry_bringup.entry_runtime",
    "sentry_bringup.attempt",
    "sentry_bringup.entry_contracts",
)

def normalize_request(request):
    allowed = {
        "entry",
        "world",
        "robot_radius",
        "device",
        "tag_filter",
        "self_filter",
        "map",
        "mount",
        "legacy_validation",
        "tuning_overrides",
    }
    if set(request) - allowed:
        raise ValueError("Unknown request fields: " + str(set(request) - allowed))
    entry = request.get("entry")
    if entry not in ENTRIES:
        raise ValueError("Unsupported entry")
    defaults = dict(
        world="height_gate_test" if entry in ("simulation", "production_sim") else "",
        robot_radius=None,
        device="/dev/gimbal",
        tag_filter="strict",
        self_filter="chassis_520_near",
        map="",
        mount="inverted_520",
        legacy_validation=True,
        tuning_overrides={},
    )
    if entry == "simulation":
        defaults.update(mount="legacy", self_filter="configured", legacy_validation=False)
    if entry == "standalone_frame":
        defaults.update(legacy_validation=False)
    result = dict(defaults, **request)
    if type(result["tuning_overrides"]) is not dict:
        raise ValueError("Invalid tuning overrides")
    from sentry_config.legacy_schema import validate_value

    for key, value in result["tuning_overrides"].items():
        validate_value(key, value)
    if entry.startswith("first_trial/"):
        if not re.fullmatch(r"trial_[A-Za-z0-9][A-Za-z0-9_-]*", result["world"]):
            raise ValueError("trial_ world required")
        if result["mount"] != "inverted_520" or result["legacy_validation"] is not True:
            raise ValueError("Unsupported first-trial mount/policy")
    radius = result["robot_radius"]
    if entry != "standalone_frame" and (
        type(radius) not in (float, int)
        or isinstance(radius, bool)
        or not math.isfinite(radius)
        or radius <= 0
    ):
        raise ValueError("Explicit finite positive robot_radius required")
    # Independent certified minimum, not a default read from editable model data.
    # @3 also checks the frozen actual model; shrinking it cannot relax this floor.
    if entry == 'production_sim' and radius < math.hypot(.26, .25):
        raise ValueError('Radius does not enclose nominal simulation body')
    if entry in ("simulation", "production_sim") and not re.fullmatch(
        r"[A-Za-z0-9_-]+", result["world"]
    ):
        raise ValueError("Invalid simulation world name")
    if result["tag_filter"] not in ("strict", "legacy", "reject_adhesion") or result[
        "self_filter"
    ] not in ("configured", "off", "chassis_520", "chassis_520_near"):
        raise ValueError("Invalid sensor filter")
    if result["mount"] not in ("legacy", "inverted_520") or (
        result["self_filter"].startswith("chassis_520") and result["mount"] != "inverted_520"
    ):
        raise ValueError("Filter/mount mismatch")
    if (
        not isinstance(result["device"], str)
        or not result["device"].startswith("/dev/")
        or any(c.isspace() for c in result["device"])
    ):
        raise ValueError("Invalid device path")
    if type(result["legacy_validation"]) is not bool:
        raise ValueError("legacy_validation must be boolean")
    return result

def _entry_policy_current(plan):
    data = plan.document
    request = data["request"]
    entry = request["entry"]
    if entry == "standalone_frame":
        return dict(status="supported", checks=[], runtime_health="not_observed")
    parameters = {
        n.lstrip("/"): v for p in data["processes"].values() for n, v in p["nodes"].items()
    }
    for node, values in data["defaults"].items():
        for key, row in values.items():
            parameters[node.lstrip("/")].setdefault(key, row["value"])
    checks = readiness_policy.evaluate(
        {"参数": parameters},
        mode="mapping" if entry == "first_trial/mapping" else "navigation",
        simulation=entry == "simulation",
        required_radius=request["robot_radius"],
        startup_held=entry != "simulation",
    )
    # Select the unchanged pure parameter predicates, never synthetic health.
    selected = [
        r
        for r in checks
        if any(
            r["项目"].startswith(node + ".")
            or r["项目"].startswith(node + " ")
            and r["项目"].split(" ", 1)[1] in ("通行半径", "使用圆形包络", "膨胀覆盖车体", "障碍与膨胀插件")
            for node in parameters
        )
    ]
    if "bridge" in data["processes"]:
        bridge = data["processes"]["bridge"]["nodes"]["/sentry_bridge"]
        selected.append(
            {
                "项目": "真实桥启动设置",
                "通过": bridge.get("use_serial") is True
                and bridge.get("mock_serial") is False
                and bridge.get("decision_default_permit") is False,
                "详情": bridge,
            }
        )
    return dict(
        status="supported" if all(r["通过"] for r in selected) else "policy_not_supported",
        checks=selected,
        runtime_health="not_observed",
    )

def _runtime_config_coverage(data, request):
    """@3 adds explicit values formerly read only from node fallback defaults."""
    entry_contracts.v2_lio_timeout_coverage(data, request)
    processes = data['processes']
    if 'scan_gate' in processes:
        values = processes['scan_gate']['nodes']['/mapping_scan_gate']
        layout.validate_runtime_parameters('scan_gate', values)
    if 'sim_executor' in processes:
        required = {'simulation_runtime', 'simulation_body'}
        if not required <= data['resources'].keys() or any(data['resources'][key]['kind'] != 'file' for key in required):
            raise ValueError('entry@3 requires frozen simulation runtime/body resources')
        payloads = resource_payloads(data['resources'])
        layout.simulation_runtime_bytes(payloads['resources/simulation_runtime'])
        body = layout.body_profile(payloads['resources/simulation_body'])
        if request['entry'] == 'production_sim' and request['robot_radius'] < math.hypot(body['x'], body['y']) / 2:
            raise ValueError('Radius does not enclose nominal simulation body')
        values = processes['sim_executor']['nodes']['/sim_chassis_executor']
        layout.validate_runtime_parameters('sim_executor', {name: values.get(name) for name in (
            'joint_timeout_s', 'max_accel', 'publish_rate_hz')})
