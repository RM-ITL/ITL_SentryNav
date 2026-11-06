"""Registered complete entry compiler. Preparation reads resources; emission never resolves defaults."""
import copy
import importlib
import math
from pathlib import Path
import re
import shutil
import subprocess
import sys
import tempfile

import yaml
from sentry_config.data import TuningSource, configuration_info
from sentry_config.core import load_yaml, source_locations, typed_equal
from sentry_config.components import (
    READ_ONLY_EFFECT,
    READ_ONLY_PARAMETERS,
    component_parameters,
)
from sentry_config.execution import execution_parameters
from sentry_config.navigation import (
    radius_rewrites,
    validation_parameters,
    select_nav_profile,
    self_filter_config,
)
from sentry_config.plan import RunPlan, InputSnapshot, sha256, stable_read, load_bundle
from sentry_config.resources import resource, resource_payloads, bind_values, verify_references
from sentry_config.ros_yaml import parse, flatten, resolve_layers
from sentry_config.map_validation import validate_map_pair
from sentry_config import native_localization, layout, localizationgen
from sentry_config.application import Application, frozen_settings
from sentry_config.plan import canonical
from .execution_plan import ROLES as EXEC_ROLES, REMAPPINGS as EXEC_REMAPS
from . import entry_contracts, readiness_policy

ROLES = dict(
    EXEC_ROLES,
    **{
        "description": ("robot_state_publisher", "robot_state_publisher", "/robot_state_publisher"),
        "livox": ("livox_ros_driver2", "livox_ros_driver2_node", "/livox_lidar_publisher"),
        "sensor": ("sentry_sensor_pipeline", "mid360_pipeline_node", "/mid360_pipeline_node"),
        "point_lio": ("point_lio", "pointlio_mapping", "/point_lio"),
        "pose_adapter": ("sentry_localization", "pose_adapter_node", "/pose_adapter"),
        "map_to_odom": ("tf2_ros", "static_transform_publisher", "/lio_only_map_to_odom"),
        "loam": ("loam_interface", "loam_interface_node", "/loam_interface"),
        "terrain": ("terrain_analysis", "terrainAnalysis", "/terrain_analysis"),
        "terrain_ext": ("terrain_analysis_ext", "terrainAnalysisExt", "/terrain_analysis_ext"),
        "map_server": ("nav2_map_server", "map_server", "/map_server"),
        "map_manager": (
            "nav2_lifecycle_manager",
            "lifecycle_manager",
            "/lifecycle_manager_map_server",
        ),
        "controller": ("nav2_controller", "controller_server", "/controller_server"),
        "planner": ("nav2_planner", "planner_server", "/planner_server"),
        "behavior": ("nav2_behaviors", "behavior_server", "/behavior_server"),
        "bt": ("nav2_bt_navigator", "bt_navigator", "/bt_navigator"),
        "smoother": ("nav2_smoother", "smoother_server", "/smoother_server"),
        "waypoint": ("nav2_waypoint_follower", "waypoint_follower", "/waypoint_follower"),
        "navigation_manager": (
            "nav2_lifecycle_manager",
            "lifecycle_manager",
            "/lifecycle_manager_navigation",
        ),
        "projection": (
            "pointcloud_to_laserscan",
            "pointcloud_to_laserscan_node",
            "/mapping_pointcloud_to_laserscan",
        ),
        "scan_gate": ("sentry_sensor_pipeline", "mapping_scan_gate", "/mapping_scan_gate"),
        "slam": ("slam_toolbox", "sync_slam_toolbox_node", "/slam_toolbox"),
        "sim_executor": ("sentry_simulation", "sim_chassis_executor", "/sim_chassis_executor"),
    }
)
NAV = ["controller", "planner", "behavior", "bt", "smoother", "waypoint", "navigation_manager"]
TERRAIN = ["loam", "terrain", "terrain_ext"]
BASE = ["description", "sensor", "point_lio", "pose_adapter", "map_to_odom"]
LIFECYCLE = {
    "/controller_server",
    "/planner_server",
    "/behavior_server",
    "/bt_navigator",
    "/smoother_server",
    "/waypoint_follower",
    "/map_server",
    "/local_costmap/local_costmap",
    "/global_costmap/global_costmap",
    "/slam_toolbox",
}
ENTRIES = (
    "first_trial/navigation",
    "first_trial/mapping",
    "standalone_frame",
    "simulation",
    "production_sim",
)
MODULES = (
    "sentry_config",
    "sentry_config.core",
    "sentry_config.schema",
    "sentry_config.data",
    "sentry_config.execution",
    "sentry_config.components",
    "sentry_config.layout",
    "sentry_config.application",
    "sentry_config.geometry",
    "sentry_config.native_contracts",
    "sentry_config.mppi_contract",
    "sentry_config.native_registry",
    "sentry_config.native_localization",
    "sentry_config.legacy_schema",
    "sentry_config.legacy_execution",
    "sentry_config.legacy_layout",
    "sentry_bringup.legacy_entry_v3",
    "sentry_bringup.legacy_readiness_policy",
    "sentry_bringup.legacy_health_state_contract",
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


def inactive_parameters(processes):
    """Audited Humble 1.1.20 declarations, not a blanket ignore of missing keys.

    These inputs remain in the emitted files and provenance. Their absence
    must be observed, and an unexpected declaration invalidates the contract.
    """
    result = {}
    for role, p in processes.items():
        for node, values in p["nodes"].items():
            keys = {}
            if role == "behavior":
                keys.update(
                    {
                        k: "not_declared_nav2_behaviors_1.1.20"
                        for k in (
                            "local_costmap_topic",
                            "global_costmap_topic",
                            "local_footprint_topic",
                            "global_footprint_topic",
                        )
                        if k in values
                    }
                )
            if node in ("/local_costmap/local_costmap", "/global_costmap/global_costmap"):
                keys.update(
                    {
                        k: "not_declared_intensity_obstacle_layer_humble"
                        for k in (
                            "intensity_voxel_layer.tf_filter_tolerance",
                            "intensity_voxel_layer.track_unknown_space",
                        )
                        if k in values
                    }
                )
            if (
                role == "controller"
                and node == "/controller_server"
                and "general_goal_checker" not in values.get("goal_checker_plugins", [])
            ):
                keys.update(
                    {
                        k: "inactive_goal_checker_plugin"
                        for k in values
                        if k.startswith("general_goal_checker.")
                    }
                )
            if keys:
                result[node] = keys
    return result


def default_contracts(processes):
    result = {}
    for p in processes.values():
        for node, values in p["nodes"].items():
            if (
                node in ("/local_costmap/local_costmap", "/global_costmap/global_costmap")
                and "footprint" not in values
            ):
                result[node] = {
                    "footprint": dict(value="[]", package="nav2_costmap_2d", version="1.1.20")
                }
            if node == "/behavior_server":
                result[node] = {
                    name: dict(value=value, package="nav2_behaviors", version="1.1.20")
                    for name, value in (
                        ("costmap_topic", "local_costmap/costmap_raw"),
                        ("footprint_topic", "local_costmap/published_footprint"),
                    )
                    if name not in values
                }
    return result


def coverage_report(plan):
    data = plan.document
    wanted = set(data["request"]["tuning_overrides"])
    used = set()

    def walk(value):
        if isinstance(value, dict):
            if value.get("key") in wanted:
                used.add(value["key"])
            for child in value.values():
                walk(child)
        elif isinstance(value, list):
            for child in value:
                walk(child)

    for process in data["processes"].values():
        walk(process["provenance"])
    disabled = {
        role: "not selected by " + data["request"]["entry"]
        for role in set(ROLES) - set(data["processes"])
    }
    disabled.update(
        small_gicp_relocalization="lio_only / no localization in standalone",
        amcl="external localization owner",
        legacy_decision="disabled",
        odin="not a supported entry component",
    )
    return dict(
        processes=len(data["processes"]),
        nodes=sum(len(p["nodes"]) for p in data["processes"].values()),
        explicit_parameters=sum(
            len(v) for p in data["processes"].values() for v in p["nodes"].values()
        ),
        version_verified_defaults=data["defaults"],
        inactive_inputs=data["inactive"],
        disabled_components=disabled,
        unused_preview_overrides=sorted(wanted - used),
        runtime_observed=False,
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
        "startup_timeout_s",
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
    from sentry_config.schema import validate_value

    for key, value in result["tuning_overrides"].items():
        validate_value(key, value)
    if "startup_timeout_s" in result:
        value = result["startup_timeout_s"]
        if type(value) is not float or not math.isfinite(value) or value <= 0:
            raise ValueError('startup_timeout_s must be a finite positive float')
    if entry.startswith("first_trial/"):
        if not re.fullmatch(r"[A-Za-z0-9][A-Za-z0-9_-]*", result["world"]):
            raise ValueError("Valid explicit map world required")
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
    # The selected frozen model supplies the geometry constraint at plan validation.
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


def role_set(request):
    entry = request["entry"]
    if entry == "standalone_frame":
        return ["adapter", "gate"]
    if entry == "first_trial/mapping":
        return [
            "description",
            "livox",
            "sensor",
            "point_lio",
            "pose_adapter",
            "map_to_odom",
            *TERRAIN,
            "projection",
            "scan_gate",
            "slam",
        ]
    if entry == "first_trial/navigation":
        return [
            "description",
            "adapter",
            "gate",
            "livox",
            "sensor",
            "point_lio",
            "pose_adapter",
            "map_to_odom",
            "map_server",
            "map_manager",
            *TERRAIN,
            *NAV,
            "bridge",
        ]
    roles = [*BASE, "adapter", "gate", "sim_executor", *TERRAIN, *NAV]
    if entry == "production_sim" or request["map"]:
        roles += ["map_server", "map_manager"]
    if entry == "production_sim":
        roles += ["bridge"]
    return roles


def expected_remaps(role, request):
    sim = request["entry"] in ("simulation", "production_sim")
    if role in ("point_lio", "pose_adapter", "map_to_odom"):
        return [["/tf", "tf"], ["/tf_static", "tf_static"]]
    if role == "adapter":
        return [
            [
                "cmd_vel",
                "/cmd_vel_sim"
                if sim
                else "/cmd_vel_gated"
                if request["entry"] != "standalone_frame"
                else "/cmd_vel",
            ]
        ]
    if role == "gate":
        result = copy.deepcopy(EXEC_REMAPS["gate"])
        result[0][1] = (
            "/cmd_vel_sim"
            if sim
            else "/cmd_vel"
            if request["entry"] == "standalone_frame"
            else "/cmd_vel_gated"
        )
        result[1][1] = (
            "/cmd_vel_safe_sim"
            if sim
            else "/cmd_vel_safe"
            if request["entry"] == "standalone_frame"
            else "/cmd_vel"
        )
        return result
    if role == "bridge" and sim:
        return [
            ["cmd_vel", "/cmd_vel_safe_sim"],
            ["serial/gimbal_joint_state", "/sim/unused_gimbal_feedback"],
        ]
    if role in ("controller", "behavior"):
        return [["cmd_vel", "cmd_vel_nav2_result"]]
    if role == "projection":
        return [["cloud_in", "/terrain_map_ext"], ["scan", "/mapping/scan_raw"]]
    if role == "scan_gate":
        return [["scan_in", "/mapping/scan_raw"], ["scan_out", "/mapping/scan"]]
    return []


class Inputs:
    def __init__(self, workspace=None, overrides=None, config_file=None):
        if config_file is not None and (workspace is not None or overrides):
            raise ValueError("Explicit tuning requires installed compiler; no source/preview mixing")
        self.workspace = Path(workspace).resolve() if workspace else None
        self.snapshot = InputSnapshot()
        self.resources = {}
        self.prefixes = {}
        self.overrides = overrides or {}
        self.config_file = config_file
        self.tuning_source = None
        self.application = None
        self.generated_inputs = set()
        self.nav2_context = None
        self.component_inputs = None
        self.localization_used = set()
        self.localization_trace_sources = {}
        self.localization_origins = {}

    def prefix(self, package):
        from ament_index_python.packages import get_package_prefix

        if package not in self.prefixes:
            self.prefixes[package] = Path(get_package_prefix(package)).resolve()
        return self.prefixes[package]

    def share(self, package):
        if self.workspace and (self.workspace / "src" / package).exists():
            return self.workspace / "src" / package
        return self.prefix(package) / "share" / package

    def path(self, package, relative):
        if self.application is not None and self.application.full:
            selected = self.application.path(package, relative)
            if selected is not None:
                return selected
        if self.workspace and (self.workspace / 'src' / package).exists():
            return layout.source_asset(self.workspace, package, relative, self.snapshot)
        return self.share(package) / relative

    def read(self, package, relative):
        identifier = package + '/' + relative
        if identifier in self.generated_inputs:
            return self.snapshot.payload(identifier)
        if self.application is not None and self.application.full:
            raw = self.application.generated(package, relative)
            if package == 'sentry_localization' and relative == localizationgen.OUTPUT:
                raw = localizationgen.render(localizationgen.compose(
                    self.read(package, localizationgen.BASE), self.read(package, localizationgen.DIFFERENCES),
                    preserve_algorithm=True))
            if package == 'sentry_localization' and relative == 'config/mapping_terrain.yaml':
                from sentry_config.nav2gen import derive_mapping_terrain
                _, raw = derive_mapping_terrain(self.application.nav('nav2_params_terrain_static.yaml'))
            if raw is not None:
                self.snapshot.derive(identifier, raw)
                self.generated_inputs.add(identifier)
                return raw
        return self.snapshot.read(identifier, self.path(package, relative))

    def components(self):
        if self.component_inputs is None:
            root = self.application.root if self.application is not None and self.application.full else (
                layout.config_root(self.workspace) if self.workspace else self.share('sentry_config') / 'config')
            self.component_inputs = layout.component_defaults(root, self.snapshot)
        return self.component_inputs

    def file(self, key, package, relative):
        self.resources[key] = resource(self.read(package, relative))
        return "resource://" + key

    def identity(self, roles, modules=MODULES):
        base = self.prefix("sentry_bringup").parent if self.workspace is None else None
        for name in modules:
            m = importlib.import_module(name)
            # symlink-install 下安装态模块文件是指向本仓源码的链接：先按导入路径判断是否位于
            # 安装前缀内，再以 resolve 后路径兜底实体拷贝；直接从 src 导入的模块两者都不满足。
            p = Path(m.__file__).absolute()
            module_prefix = self.prefix(name.split(".")[0])
            if not self.workspace and not (
                p.is_relative_to(module_prefix) or p.resolve().is_relative_to(module_prefix)
            ):
                raise ValueError("Source module in installed plan: " + name)
            self.snapshot.read("module/" + name, p)
        if 'sentry_config.native_contracts' in modules:
            from sentry_config.native_contracts import CATALOG_PATH
            self.snapshot.read('module/native_parameter_catalog', CATALOG_PATH)
        self.snapshot.read("python", Path(sys.executable).resolve())
        for role in roles:
            package, executable, _ = ROLES[role]
            prefix = self.prefix(package)
            if (
                not self.workspace
                and prefix.parent != base
                and not prefix.is_relative_to("/opt/ros/humble")
            ):
                raise ValueError("Mixed package overlay: " + package)
            self.snapshot.read(
                "executable/" + package + "/" + executable, prefix / "lib" / package / executable
            )
        if "controller" in roles:
            import xml.etree.ElementTree as ET

            for package in ("nav2_behaviors", "nav2_controller", "nav2_costmap_2d",
                            "nav2_mppi_controller", "nav2_smac_planner", "nav2_smoother"):
                if ET.fromstring(self.read(package, "package.xml")).findtext("version") != "1.1.20":
                    raise ValueError("Uncertified Nav2 parameter contract: " + package)
            for package, filename in [
                ("pb_nav2_plugins", "costmap_plugins.xml"),
                ("pb_nav2_plugins", "behavior_plugin.xml"),
                ("nav2_costmap_2d", "costmap_plugins.xml"),
                ("nav2_mppi_controller", "mppic.xml"),
                ("nav2_mppi_controller", "critics.xml"),
                ("nav2_smac_planner", "smac_plugin_2d.xml"),
                ("nav2_smoother", "plugins.xml"),
            ]:
                if (
                    not self.workspace
                    and self.prefix(package).parent != base
                    and not self.prefix(package).is_relative_to("/opt/ros/humble")
                ):
                    raise ValueError("Mixed plugin overlay: " + package)
                xml = ET.fromstring(self.read(package, filename))
                libraries = [xml] if xml.tag == "library" else list(xml.iter("library"))
                for library in libraries:
                    name = library.get("path")
                    if name:
                        p = self.prefix(package) / "lib" / ("lib" + name + ".so")
                        self.snapshot.read("plugin/" + package + "/" + name, p)
            self.snapshot.read(
                "plugin/nav2_costmap_2d/core",
                self.prefix("nav2_costmap_2d") / "lib/libnav2_costmap_2d_core.so",
            )
        if not self.workspace:
            for package in (
                "sentry_config",
                "sentry_localization",
                "sentry_description",
                "sentry_sensor_pipeline",
                "sisyphus_nav",
            ):
                if self.prefix(package).parent != base:
                    raise ValueError("Mixed resource overlay: " + package)
        self.snapshot.read(
            "launch/entry", self.share("sentry_bringup") / "launch/planned_entry.launch.py"
        )
        if "sim_executor" in roles:
            share = self.share("sentry_simulation")
            if self.workspace:
                for target, source in layout.load_layout(self.workspace / 'config', self.snapshot)['assets'].items():
                    if target.startswith('sentry_simulation/config/'):
                        relative = target.split('/', 1)[1]
                        self.snapshot.read('simulation/' + relative, self.workspace / 'config' / source)
            folders = ("launch", "worlds") if 'sentry_config.application' in modules else ("launch", "worlds", "config", "models")
            for folder in folders:
                for p in sorted((share / folder).rglob("*")):
                    if p.is_file() and "__pycache__" not in p.parts:
                        self.snapshot.read("simulation/" + str(p.relative_to(share)), p)

    def prepare(self):
        if self.tuning_source is None:
            root = (self.workspace / "config" if self.workspace else self.share("sentry_config") / "config")
            self.tuning_source = TuningSource(self.snapshot, root=root, config_file=self.config_file)
            self.application = Application(self.tuning_source, root)

    def config(self, profile):
        self.prepare()
        return self.tuning_source.resolve(profile, self.overrides)

    def localization_sources(self):
        """Declared explicit localization slots for this compile; empty unless --config."""
        if self.tuning_source is None or not self.tuning_source.explicit:
            return {}
        return self.tuning_source.localization_sources()

    def localization(self, slot, relative, entry):
        """Load one sentry_localization parameter file.

        A declared explicit source replaces the installed factory file for this
        slot; the explicit file stays complete and uses known declaration/types
        and consumer constraints. Nothing is written to the install.
        """
        from sentry_config import native_localization
        from sentry_config.data import MAX_EXPLICIT_BYTES

        factory = parse(self.read("sentry_localization", relative).decode())
        self.localization_trace_sources[relative] = 'sentry_localization/' + relative
        if relative == localizationgen.OUTPUT:
            common = self.read('sentry_localization', localizationgen.BASE)
            differences = self.read('sentry_localization', localizationgen.DIFFERENCES)
            composed = localizationgen.compose(common, differences, preserve_algorithm=self.application.full)
            expected = {'/**': flatten(composed['/**']['ros__parameters'])}
            if not typed_equal(factory, expected):
                raise ValueError('Stale Point-LIO simulation output; run params generate')
            self.localization_origins[relative] = {
                key: localizationgen.DIFFERENCES if key in localizationgen.OVERRIDE_KEYS else localizationgen.BASE
                for key in expected['/**']}
        declared = self.localization_sources()
        if self.application.full and slot not in declared:
            reference_raw = self.snapshot.read('factory_contract/' + relative,
                self.prefix('sentry_localization') / 'share/sentry_localization' / relative)
            reference = parse(reference_raw.decode())
            # The current runtime simulation composition retains the configurable bias flag.
            if slot == 'point_lio' and relative == localizationgen.OUTPUT:
                reference['/**'].setdefault('mapping.initialize_gyro_bias',
                    parse(self.read('sentry_localization', localizationgen.BASE).decode())['/**']['mapping.initialize_gyro_bias'])
            native_localization.validate_external(entry, slot, factory, reference)
        if slot not in declared:
            return factory
        identifier = "localization_explicit/" + slot
        raw = self.snapshot.read(identifier, declared[slot], max_bytes=MAX_EXPLICIT_BYTES)
        external = parse(raw.decode())
        native_localization.validate_external(entry, slot, external, factory)
        self.localization_used.add(slot)
        self.localization_trace_sources[relative] = identifier
        return external

    def yaml(self, package, relative):
        return parse(self.read(package, relative).decode())

    def annotate_yaml_trace(self, trace, package):
        """Attach frozen locations, never point at a generated file as an edit source."""
        for parameters in trace.values():
            for key, rows in parameters.items():
                for row in rows:
                    relative = row["source"]
                    if not relative.startswith("config/"):
                        continue
                    identifier = self.localization_trace_sources.get(relative, package + '/' + relative)
                    explicit = identifier.startswith('localization_explicit/')
                    origin_relative = relative
                    if not explicit:
                        origin_relative = self.localization_origins.get(relative, {}).get(key, relative)
                        identifier = package + '/' + origin_relative
                    raw = self.snapshot.payload(identifier)
                    identity = self.snapshot.report().get(identifier)
                    if identity is None:
                        continue  # Pure generated input; leaf origins are handled by its generator.
                    locations = source_locations(raw.decode())
                    candidates = [(path, loc) for path, loc in locations.items()
                                  if "ros__parameters" in path and
                                  ".".join(path[path.index("ros__parameters") + 1:]) == key]
                    if len(candidates) == 1:
                        path, location = candidates[0]
                        if explicit:
                            source = identity['path']
                        else:
                            root = layout.config_root(self.workspace) if self.workspace else self.share('sentry_config') / 'config'
                            maintained = layout.load_layout(root, self.snapshot)['assets'].get(package + '/' + origin_relative)
                            source = 'config/' + maintained if maintained else f'src/{package}/{origin_relative}'
                        row['source_slot'] = relative
                        if explicit:
                            row['source'] = source
                        row["maintenance_source"] = dict(
                            file=source, key='.'.join(path), snapshot_path=identity['path'],
                            origin='explicit_native_file' if explicit else 'source' if self.workspace else 'installed_copy',
                            sha256=sha256(raw), **location)

    def source_nav_history(self, filename, raw):
        """Compose only manifest-declared functional sources; preserve exact edit locations."""
        from sentry_config import nav2gen

        directory = self.workspace / 'config'
        nav2gen.freeze_fragments(self.snapshot, directory, prefix='nav2_factory')
        profile = next(name for name, output in nav2gen.OUTPUTS.items() if output == filename)
        sources = {fragment: nav2gen.source_identifier(fragment, 'nav2_factory')
                   for fragment in nav2gen.FRAGMENTS}
        composition = nav2gen.compose(self.snapshot, profile, sources=sources, identity='source_preview')
        if not typed_equal(composition.parameters, load_yaml(raw.decode())):
            raise ValueError('Stale source Nav2 output; run params generate from root config: ' + filename)
        return {'histories': composition.histories, 'sources': composition.sources}

    def description(self, mount):
        raw = self.read("sentry_description", "urdf/sentry.urdf.xacro")
        include = self.read("sentry_description", "urdf/geometry.generated.xacro")
        # Only the audited two-file xacro graph is allowed. No arbitrary Command.
        includes = re.findall(rb'<xacro:include\s+filename="([^"]+)"', raw)
        if includes != [b"geometry.generated.xacro"] or b"<xacro:include" in include:
            raise ValueError("Unregistered xacro includes")
        import xacro

        self.snapshot.read("tool/xacro", Path(xacro.__file__))
        # The trusted xacro tool runs in a short-lived child; frozen inputs go
        # into a private temp directory, not back into source/install.
        with tempfile.TemporaryDirectory(prefix="sentry_xacro_") as directory:
            path = Path(directory) / "sentry.urdf.xacro"
            path.write_bytes(raw)
            (Path(directory) / "geometry.generated.xacro").write_bytes(include)
            result = subprocess.run(
                [
                    sys.executable,
                    "-c",
                    'import xacro,sys; doc=xacro.process_file(sys.argv[1], mappings={"lidar_mount":sys.argv[2]}); '
                    "[doc.removeChild(c) for c in list(doc.childNodes) if c.nodeType==c.COMMENT_NODE]; print(doc.toxml())",
                    str(path),
                    mount,
                ],
                capture_output=True,
                check=True,
                timeout=self.application.settings['preparation']['xacro_timeout_s'],
            )
        return result.stdout.decode().strip()

    def nav_generator_identity(self, wrapper, module_raw):
        from sentry_config import nav2gen
        dependencies = []
        for name in ('sentry_config.core', 'sentry_config.layout'):
            module = importlib.import_module(name)
            dependencies.append(self.snapshot.read('module/' + name, Path(module.__file__).absolute()))
        return nav2gen.compose_identity([wrapper, module_raw, *dependencies])

    def nav(self, filename, entry=None, *, factory=False):
        if self.application is not None and self.application.full and not factory:
            from sentry_config import native_registry
            composition = self.application.nav(filename)
            external, reference = {}, {}
            for fragment, identifier in self.application._nav_sources.items():
                external[fragment] = load_yaml(self.snapshot.payload(identifier).decode())
                raw = self.snapshot.read('factory_contract/nav/' + fragment,
                    self.prefix('sisyphus_nav') / 'share/sisyphus_nav/factory_sources' / (fragment + '.yaml'))
                reference[fragment] = load_yaml(raw.decode())
            native_registry.validate_external(entry, external, reference, composition.parameters)
            return self._nav_document(composition.output.decode()), {'histories': composition.histories}
        explicit_native = (self.tuning_source.native_sources()
                           if not factory and self.tuning_source is not None and self.tuning_source.explicit
                           else {})
        if explicit_native:
            return self.nav_explicit(filename, explicit_native, entry)
        raw = self.read("sisyphus_nav", "config/" + filename)
        if not self.workspace:
            from sentry_config import nav2gen
            from sentry_config.plan import strict_json, fields

            side = strict_json(self.read("sisyphus_nav", "config/provenance/" + filename + ".json"))
            fields(
                side,
                "schema_version profile sources histories generator_sha256 output_sha256",
                "Nav2 provenance",
            )
            wrapper = self.read("sisyphus_nav", "tools/compose_nav2_params.py")
            module = importlib.import_module("sentry_config.nav2gen")
            module_raw = self.snapshot.read("module/sentry_config.nav2gen",
                                            Path(module.__file__).absolute())
            identity = self.nav_generator_identity(wrapper, module_raw)
            if (
                type(side.get("schema_version")) is not int
                or side.get("schema_version") != 1
                or side.get("output_sha256") != sha256(raw)
                or side.get("generator_sha256") != identity
            ):
                raise ValueError("Missing/stale installed Nav2 provenance")
            # Replay the registered factory snapshot: the sidecar alone cannot
            # detect a rewritten fragment set, so compose and compare typed values.
            manifest = strict_json(self.read("sisyphus_nav", "factory_sources/manifest.json"))
            version = manifest.get('schema_version')
            fields(manifest, 'schema_version fragments generator_identity' +
                   (' source_files' if version == 2 else ''), 'Factory source snapshot')
            if (type(version) is not int or version not in (1, 2)
                    or manifest.get('generator_identity') != identity
                    or type(manifest.get('fragments')) is not dict):
                raise ValueError('Factory source snapshot identity mismatch')
            profile = next(name for name, output in nav2gen.OUTPUTS.items() if output == filename)
            sources = {}
            for fragment in nav2gen.FRAGMENTS:
                name = fragment + '.yaml'
                fragment_raw = self.read('sisyphus_nav', 'factory_sources/' + name)
                if manifest['fragments'].get(name) != sha256(fragment_raw):
                    raise ValueError('Factory source snapshot fragment mismatch: ' + name)
                sources[fragment] = 'sisyphus_nav/factory_sources/' + name
            if version == 2:
                physical = manifest['source_files']
                if not isinstance(physical, dict) or 'resources.yaml' not in physical:
                    raise ValueError('Missing functional factory source set')
                for relative, digest in physical.items():
                    layout.relative_path(relative)
                    if sha256(self.read('sisyphus_nav', 'factory_sources/' + relative)) != digest:
                        raise ValueError('Factory functional source mismatch: ' + relative)
                root = self.share('sisyphus_nav') / 'factory_sources'
                declared = layout.load_layout(root, self.snapshot, prefix='nav2_factory_layout')
                expected = {'resources.yaml'} | {p for ps in declared['nav2_fragments'].values() for p in ps}
                if set(physical) != expected:
                    raise ValueError('Factory functional source coverage mismatch')
                digests = nav2gen.freeze_fragments(self.snapshot, root, prefix='nav2_factory')
                if digests != manifest['fragments']:
                    raise ValueError('Factory fragment differs from functional sources')
                sources = {f: nav2gen.source_identifier(f, 'nav2_factory') for f in nav2gen.FRAGMENTS}
            composition = nav2gen.compose(self.snapshot, profile, sources=sources,
                                          identity=identity)
            if side["sources"] != composition.sources or side["histories"] != composition.histories:
                raise ValueError("Nav2 provenance does not match the factory snapshot")
            if not typed_equal(composition.parameters, load_yaml(raw.decode())):
                raise ValueError("Installed Nav2 output differs from frozen factory sources")
        else:
            side = self.source_nav_history(filename, raw)
        return self._nav_document(raw.decode()), side

    def nav_explicit(self, filename, explicit, entry=None):
        """Explicit native fragments replace the installed factory snapshot (P3b R1).

        Fragment-level registry checks run before any resource substitution;
        the full pass including derived keys runs after entry derivation in
        compile_entry. Nothing is written to the install.
        """
        from sentry_config import nav2gen, native_registry
        from sentry_config.data import MAX_EXPLICIT_BYTES

        _, factory_side = self.nav(filename, entry=entry, factory=True)
        profile = next(name for name, output in nav2gen.OUTPUTS.items() if output == filename)
        factory_documents, sources = {}, {}
        for fragment in nav2gen.FRAGMENTS:
            name = fragment + ".yaml"
            factory_documents[fragment] = load_yaml(
                self.read("sisyphus_nav", "factory_sources/" + name).decode())
            sources[fragment] = "sisyphus_nav/factory_sources/" + name
        external_documents = {}
        for fragment in sorted(explicit):
            identifier = "nav2_explicit/" + fragment + ".yaml"
            raw = self.snapshot.read(identifier, explicit[fragment], max_bytes=MAX_EXPLICIT_BYTES)
            external_documents[fragment] = load_yaml(raw.decode())
            sources[fragment] = identifier
        wrapper = self.read("sisyphus_nav", "tools/compose_nav2_params.py")
        module = importlib.import_module("sentry_config.nav2gen")
        module_raw = self.snapshot.read("module/sentry_config.nav2gen",
                                        Path(module.__file__).absolute())
        identity = self.nav_generator_identity(wrapper, module_raw)
        composition = nav2gen.compose(self.snapshot, profile, sources=sources, identity=identity)
        if entry is not None:
            native_registry.validate_external_fragments(entry, external_documents,
                                                        factory_documents)
        self.nav2_context = dict(external=external_documents, factory=factory_documents,
                                 merged=composition.parameters, composition=composition)
        side = {"histories": self._explicit_histories(composition, sources, explicit, factory_side.get('histories', {}))}
        return self._nav_document(composition.output.decode()), side

    def _explicit_histories(self, composition, sources, explicit, factory_histories):
        histories = {}
        for key, rows in composition.histories.items():
            entries = []
            for row in rows:
                fragment = row["file"][:-len(".yaml")]
                entry = dict(file=row["file"], value=row["value"], sha256=row["sha256"])
                for factory_row in factory_histories.get(key, []):
                    if factory_row.get('file') == row['file'] and factory_row.get('maintenance_source'):
                        entry['maintenance_source'] = copy.deepcopy(factory_row['maintenance_source'])
                if fragment in explicit:
                    content = self.snapshot.payload(sources[fragment]).decode()
                    location = source_locations(content).get(tuple(key.split("."))) or {}
                    entry["maintenance_source"] = dict(
                        file=str(explicit[fragment]), key=key,
                        snapshot_path=str(explicit[fragment]), origin="explicit_native",
                        sha256=row["sha256"], **location)
                entries.append(entry)
            histories[key] = entries
        return histories

    def _nav_document(self, text):
        def substitute(match):
            package, relative = match.groups()
            if (
                package != "sisyphus_nav"
                or not relative.startswith("behavior_trees/")
                or ".." in relative.split("/")
            ):
                raise ValueError("Unregistered resource substitution")
            key = "bt_" + Path(relative).stem
            return self.file(key, package, relative)

        text = re.sub(r"\$\(find-pkg-share ([a-z_0-9]+)\)/([A-Za-z0-9_/.-]+)", substitute, text)
        return parse(text)


def stage_of(role, request):
    production = request["entry"] == "production_sim"
    return (
        "navigation"
        if production and role in NAV + TERRAIN + ["map_server", "map_manager"]
        else "bridge"
        if production and role == "bridge"
        else "initial"
    )


def compile_entry(request, *, workspace=None, config_file=None):
    inputs = Inputs(workspace, request.get('tuning_overrides'), config_file=config_file)
    inputs.prepare()
    request = normalize_request(inputs.application.request(request))
    if 'startup_timeout_s' in request:
        inputs.application.settings['startup']['timeout_s'] = request['startup_timeout_s']
    entry = request["entry"]
    roles = role_set(request)
    sim = entry in ("simulation", "production_sim")
    mapping = entry == "first_trial/mapping"
    standalone = entry == "standalone_frame"
    production = entry == "production_sim"
    if workspace is None and request["tuning_overrides"]:
        raise ValueError("Installed entries reject preview overrides")
    tuning = inputs.config(inputs.application.profile(entry,
        'standalone_frame' if standalone else 'first_trial' if request['legacy_validation'] else 'competition'))
    inputs.resources['application'] = resource(canonical(inputs.application.settings))
    if standalone and inputs.tuning_source.explicit and (
        inputs.tuning_source.native_sources() or inputs.tuning_source.localization_sources()
    ):
        raise ValueError("standalone_frame does not accept native sources")
    if sim:
        inputs.file('simulation_runtime', 'sentry_simulation', 'config/runtime.yaml')
        inputs.file('simulation_bridge', 'sentry_simulation', 'config/ros_gz_bridge.yaml')
        inputs.file('simulation_body', 'sentry_simulation', 'config/body_profiles.yaml')
        model = "sentry_inverted" if request["mount"] == "inverted_520" else "sentry"
        for key, relative in [
            ("simulation_world", "worlds/" + request["world"] + ".sdf"),
            ("simulation_model", "models/" + model + "/model.sdf"),
            ("simulation_drive", "config/force_control_plugin.sdf"),
        ]:
            raw = inputs.read("sentry_simulation", relative)
            inputs.resources[key] = (resource(raw) if inputs.application.full and key != 'simulation_world' else resource(
                raw, path=inputs.path("sentry_simulation", relative).resolve(), kind="reference"))
    processes = {}
    stages = {}
    unresolved = []

    def add(role, values=None, nodes=None, trace=None):
        package, executable, node = ROLES[role]
        nodes = {node: values or {}} if nodes is None else nodes
        if trace is None:
            trace = {
                n: {
                    k: dict(source="registered entry binding", value=v, entry=entry)
                    for k, v in p.items()
                }
                for n, p in nodes.items()
            }
            from sentry_config.schema import BINDINGS

            group = "pose_adapter" if role == "pose_adapter" else role
            if group in BINDINGS:
                for name, key in BINDINGS[group].items():
                    trace[node][name] = tuning.explain(key)
            component_role = 'pose' if role == 'pose_adapter' else role
            if component_role in layout.COMPONENT_FILES:
                relative = layout.COMPONENT_FILES[component_role]
                raw = inputs.snapshot.payload('component_config/' + relative)
                locations = source_locations(raw.decode())
                for name, value in inputs.components()[component_role].items():
                    if name in trace[node]:
                        location = locations.get(('/**', 'ros__parameters', name), {})
                        trace[node][name].update(
                            source='config/' + relative,
                            maintenance_source=dict(file='config/' + relative,
                                key='/**.ros__parameters.' + name, origin='functional_config',
                                sha256=sha256(raw), **location),
                            configured_value=value,
                            entry_override=nodes[node][name] if nodes[node][name] != value else None)
            if role in ("sensor", "livox"):
                for name in READ_ONLY_PARAMETERS.get(role, ()):
                    if name in trace[node]:
                        trace[node][name]["effect"] = READ_ONLY_EFFECT
                if role == "livox":
                    trace[node]["lvx_file_path"]["resource_condition"] = "unused in live data_src=0"
            if role == "pose_adapter":
                for name in READ_ONLY_PARAMETERS.get("pose", ()):
                    if name in trace[node]:
                        trace[node][name]["effect"] = READ_ONLY_EFFECT
        processes[role] = dict(
            package=package,
            executable=executable,
            nodes=nodes,
            remappings=expected_remaps(role, request),
            arguments=["--frame-id", "map", "--child-frame-id", "odom"]
            if role == "map_to_odom"
            else [],
            provenance=trace,
        )
        stages[role] = stage_of(role, request)

    if not mapping:
        for role in ("adapter", "gate"):
            values = execution_parameters(role, tuning)
            if sim:
                values["use_sim_time"] = True
            if role == "gate" and not standalone:
                values.update(
                    startup_inhibit=entry != "simulation",
                    require_terrain=True,
                    require_bridge_status=entry != "simulation",
                )
            add(role, values)
        if "bridge" in roles:
            values = execution_parameters(
                "bridge",
                tuning,
                dict(use_serial=True, mock_serial=False, device_name=request["device"]),
            )
            if production:
                inputs.resources["pty"] = resource(
                    kind="deferred_device", producer="sim_production_fixture"
                )
                unresolved.append("resource:pty")
                values.update(device_name="resource://pty", use_sim_time=True)
            add("bridge", values)
    if not standalone:
        add(
            "description",
            dict(robot_description=inputs.description(request["mount"]), use_sim_time=sim),
        )
        if "livox" in roles:
            add(
                "livox",
                component_parameters(
                    "livox",
                    defaults=inputs.components(),
                    overrides={
                        "user_config_path": inputs.file(
                            "livox_json", "sentry_sensor_pipeline", "config/mid360_livox.json"
                        )
                    },
                ),
            )
        add(
            "sensor",
            component_parameters(
                "sensor", defaults=inputs.components(),
                overrides={"use_sim_time": sim, "require_custom_msg": not sim}
            ),
        )
        path = "config/point_lio_mid360_simulation.yaml" if sim else "config/point_lio_mid360.yaml"
        layers = [(path, inputs.localization("point_lio", path, entry))]
        profile = request["self_filter"]
        if profile.startswith("chassis_520"):
            path = "config/" + self_filter_config(profile, request["mount"])
            layers.append((path, inputs.localization("self_filter", path, entry)))
        elif profile == "off":
            layers.append(("filter off", {"/**": {"preprocess.self_filter_enable": False}}))
        layers.append(
            (
                "explicit clock/tag",
                {
                    "/**": {
                        "use_sim_time": sim,
                        "preprocess.mid360_tag_filter": request["tag_filter"],
                    }
                },
            )
        )
        values, trace = resolve_layers(layers, ["/point_lio"])
        inputs.annotate_yaml_trace(trace, "sentry_localization")
        for name, effect in native_localization.read_only_effects("point_lio").items():
            for row in trace["/point_lio"].get(name, []):
                row["effect"] = effect
        add("point_lio", nodes=values, trace=trace)
        add("pose_adapter", component_parameters("pose", tuning, {"use_sim_time": sim}, defaults=inputs.components()))
        add("map_to_odom", {"use_sim_time": sim})
        if mapping:
            terrain = inputs.yaml("sentry_localization", "config/mapping_terrain.yaml")
            certified, terrain_side = inputs.nav("nav2_params_terrain_static.yaml", entry=entry)
            if inputs.nav2_context is not None:
                # Mapping shares the composed terrain values; the installed
                # mapping_terrain.yaml stays a factory artifact.
                from sentry_config import nav2gen
                derived, _ = nav2gen.derive_mapping_terrain(inputs.nav2_context["composition"])
                terrain = {"/" + node: flatten(section["ros__parameters"])
                           for node, section in derived.items()}
            for role in TERRAIN:
                node = ROLES[role][2]
                if terrain[node] != dict(certified[node], use_sim_time=False):
                    raise ValueError("Stale mapping terrain output")
            for role in TERRAIN:
                node = ROLES[role][2]
                traces = {node: {key: dict(value=value, source="mapping_terrain.yaml",
                    history=terrain_side.get("histories", {}).get(
                        node.lstrip("/") + ".ros__parameters." + key, []))
                    for key, value in terrain[node].items()}}
                add(role, terrain[node], trace=traces)
            projection_nodes, projection_trace = resolve_layers(
                [('config/mapping_projection.yaml', inputs.localization(
                    'mapping_projection', 'config/mapping_projection.yaml', entry))],
                [ROLES['projection'][2]])
            inputs.annotate_yaml_trace(projection_trace, 'sentry_localization')
            add('projection', nodes=projection_nodes, trace=projection_trace)
            scan_nodes, scan_trace = resolve_layers(
                [('config/mapping_scan_gate.yaml', inputs.yaml('sentry_sensor_pipeline', 'config/mapping_scan_gate.yaml'))],
                ['/mapping_scan_gate'])
            inputs.annotate_yaml_trace(scan_trace, 'sentry_sensor_pipeline')
            add('scan_gate', nodes=scan_nodes, trace=scan_trace)
            slam_nodes, slam_trace = resolve_layers(
                [('config/slam_toolbox_lio_mapping.yaml', inputs.localization(
                    'slam_toolbox', 'config/slam_toolbox_lio_mapping.yaml', entry))],
                [ROLES['slam'][2]])
            inputs.annotate_yaml_trace(slam_trace, 'sentry_localization')
            add('slam', nodes=slam_nodes, trace=slam_trace)
        else:
            static = not sim or production or bool(request["map"])
            filename = select_nav_profile(static, sim, True)
            nav, side = inputs.nav(filename, entry=entry)
            # Reuse the existing max(source, radius + padding) implementation.
            nested = {
                name: {
                    name: {
                        "ros__parameters": {
                            "footprint": nav["/" + name + "/" + name].get("footprint", ""),
                            "inflation_layer": {
                                "inflation_radius": nav["/" + name + "/" + name][
                                    "inflation_layer.inflation_radius"
                                ]
                            },
                        }
                    }
                }
                for name in ("local_costmap", "global_costmap")
            }
            rewrites, radius_trace = radius_rewrites(nested, request["robot_radius"], tuning)
            for key, value in rewrites.items():
                parts = key.split(".ros__parameters.")
                node = "/" + parts[0].replace(".", "/")
                nav[node][parts[1]] = float(value)
            for role in TERRAIN + NAV:
                if role == "navigation_manager":
                    add(
                        role,
                        dict(
                            autostart=True,
                            node_names=[ROLES[r][2].lstrip("/") for r in NAV[:-1]],
                            use_sim_time=sim,
                        ),
                    )
                    continue
                node = ROLES[role][2]
                nodes = {node: dict(nav.get(node, {}), use_sim_time=sim)}
                if role in ("controller", "planner"):
                    child = (
                        "/local_costmap/local_costmap"
                        if role == "controller"
                        else "/global_costmap/global_costmap"
                    )
                    nodes[child] = dict(nav[child], use_sim_time=sim)
                if role == "controller" and request["legacy_validation"]:
                    nodes[node].update(
                        flatten(
                            validation_parameters(tuning)["controller_server"]["ros__parameters"]
                        )
                    )
                traces = {
                    n: {
                        k: dict(
                            value=v,
                            source=filename,
                            history=side.get("histories", {}).get(
                                n.lstrip("/").replace("/", ".") + ".ros__parameters." + k, []
                            ),
                            radius_derivation=radius_trace
                            if k in ("robot_radius", "inflation_layer.inflation_radius")
                            else None,
                        )
                        for k, v in params.items()
                    }
                    for n, params in nodes.items()
                }
                for n, params in nodes.items():
                    for key, value in params.items():
                        if key == "use_sim_time":
                            traces[n][key]["source"] = "entry clock"
                            traces[n][key]["history"] = [
                                *traces[n][key]["history"],
                                dict(source="entry clock", value=value),
                            ]
                        elif key in ("robot_radius", "inflation_layer.inflation_radius"):
                            traces[n][key]["source"] = "radius_rewrites"
                            traces[n][key]["history"] = [
                                *traces[n][key]["history"],
                                dict(source="radius_rewrites", value=value, inputs=radius_trace),
                            ]
                if role == "controller" and request["legacy_validation"]:
                    overlay = flatten(
                        validation_parameters(tuning)["controller_server"]["ros__parameters"]
                    )
                    logical = {
                        "FollowPath.vx_max": "controller_axis_speed_mps",
                        "FollowPath.vx_min": "controller_axis_speed_mps",
                        "FollowPath.vy_max": "controller_axis_speed_mps",
                        "FollowPath.wz_max": "angular_speed_radps",
                        "progress_checker.required_movement_radius": "progress_radius_m",
                        "progress_checker.movement_time_allowance": "progress_timeout_s",
                        "xy_only_goal_checker.xy_goal_tolerance": "xy_goal_tolerance_m",
                        "xy_only_goal_checker.yaw_goal_tolerance": "yaw_goal_tolerance_rad",
                    }
                    for key, value in overlay.items():
                        row = traces[node][key]
                        row["source"] = "validation_parameters"
                        row["history"] = [
                            *row["history"],
                            dict(
                                source="validation_parameters",
                                value=value,
                                rule="negate" if key == "FollowPath.vx_min" else "direct",
                                logical=tuning.explain("navigation.validation." + logical[key])
                                if key in logical
                                else None,
                            ),
                        ]
                add(role, nodes=nodes, trace=traces)
            if static:
                if production:
                    inputs.resources["map_yaml"] = resource(
                        kind="deferred_map", producer="sim_production_fixture"
                    )
                    unresolved.append("resource:map_yaml")
                else:
                    path = (
                        Path(request["map"])
                        if request["map"]
                        else inputs.share("sentry_localization")
                        / "maps/reality"
                        / (request["world"] + ".yaml")
                    )
                    # 安装态地图可能是 symlink-install 或地图事务工具装的链接：默认路径下只接受
                    # 指向本仓 src 地图目录同名文件的链接（见 checked_file）；显式 --map 维持原判定。
                    if inputs.workspace:
                        root = inputs.workspace
                    else:
                        root = inputs.prefix("sentry_localization").parent.parent
                    source_directory = (
                        None if request["map"] else root / "src/sentry_localization/maps/reality"
                    )
                    evidence = validate_map_pair(
                        path, path.with_suffix(".pgm").name, source_directory=source_directory
                    )
                    for key, name in [("map_yaml", "yaml_path"), ("map_image", "image_path")]:
                        p = Path(evidence[name])
                        raw = inputs.snapshot.read("resource/" + key, p)
                        inputs.resources[key] = resource(raw, path=p.resolve(), kind="reference")
                add("map_server", dict(yaml_filename="resource://map_yaml", use_sim_time=sim))
                add(
                    "map_manager", dict(autostart=True, node_names=["map_server"], use_sim_time=sim)
                )
            if sim:
                executor_document = inputs.yaml('sentry_simulation', 'config/executor.yaml')
                if set(executor_document) != {'/sim_chassis_executor'}:
                    raise ValueError('Simulation executor selector mismatch')
                layout.validate_runtime_parameters('sim_executor', executor_document['/sim_chassis_executor'])
                nodes, traces = resolve_layers([
                    ('config/executor.yaml', executor_document),
                    ('registered entry binding', {'/sim_chassis_executor': dict(
                        use_sim_time=True,
                        input_topic='/sim/serial_cmd_vel' if production else '/cmd_vel_safe_sim',
                        input_timeout_s=tuning.values['execution.command_timeout_s'],
                        output_topic='/cmd_vel_chassis_sim', joint_states_topic='/sim/joint_states',
                        gimbal_joint_name='chassis_to_big_yaw')})], ['/sim_chassis_executor'])
                traces['/sim_chassis_executor']['input_timeout_s'][-1]['logical'] = tuning.explain('execution.command_timeout_s')
                inputs.annotate_yaml_trace(traces, 'sentry_simulation')
                add('sim_executor', nodes=nodes, trace=traces)
    if inputs.nav2_context is not None:
        from sentry_config import native_registry
        native_registry.validate_external(
            entry, inputs.nav2_context["external"], inputs.nav2_context["factory"],
            inputs.nav2_context["merged"],
            native_registry.derived_values(entry, request, tuning))
    unused_localization = set(inputs.localization_sources()) - inputs.localization_used
    if unused_localization:
        raise ValueError("Explicit localization source not used by this entry: "
                         + str(sorted(unused_localization)))
    if set(processes) != set(roles):
        raise ValueError("Entry role coverage mismatch")
    inputs.identity(roles)
    inputs.snapshot.verify()
    ordered = {role: processes[role] for role in roles}
    contract = entry_contracts.current()
    plan = RunPlan(
        dict(
            schema_version=2,
            entry=entry + contract.suffix,
            scope=contract.scope,
            policy=contract.policy,
            mode="source_preview" if workspace else "installed",
            processes=ordered,
            inputs=inputs.snapshot.report(),
            unresolved=unresolved,
            request=request,
            resources=inputs.resources,
            lifecycle={n: n in LIFECYCLE for p in ordered.values() for n in p["nodes"]},
            stages=stages,
            parent=None,
            defaults=default_contracts(ordered),
            inactive=inactive_parameters(ordered),
        )
    )
    if contract.coverage_check is not None:
        contract.coverage_check(plan.document, request)
    return plan


def entry_policy(plan):
    """按 scope 版本分派入口策略；旧计划用冻结契约，新计划用当前实现。"""
    return entry_contracts.contract_for(plan.document["scope"]).entry_policy(plan)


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
        expected_parameters=parameters,
        settings=frozen_settings(plan)['readiness'],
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


def validate_entry(plan, *, installed=False, stage=None, inspect=False):
    data = plan.document
    if data["schema_version"] != 2:
        raise ValueError("Unsupported entry plan")
    contract = entry_contracts.contract_for(data["scope"])
    if data["policy"] != contract.policy:
        raise ValueError("Unsupported entry plan policy")
    configuration_info(data)  # Validate recorded origin, never reload a frozen tuning file.
    request = dict(data["request"])
    request.pop("bindings", None)
    request = contract.normalize_request(request)
    if data["entry"] != request["entry"] + contract.suffix or set(data["processes"]) != set(
        contract.role_set(request)
    ):
        raise ValueError("Entry role identity/coverage mismatch")
    if set(data["stages"]) != set(data["processes"]):
        raise ValueError("Stage coverage mismatch")
    if data["inactive"] != contract.inactive_parameters(data["processes"]):
        raise ValueError("Uncertified inactive parameter exclusions")
    if data["defaults"] != contract.default_contracts(data["processes"]):
        raise ValueError("Uncertified default contracts")
    if data["lifecycle"] != {
        n: n in contract.lifecycle for p in data["processes"].values() for n in p["nodes"]
    }:
        raise ValueError("Uncertified lifecycle metadata")
    if sorted(data["unresolved"]) != sorted(
        "resource:" + key
        for key, r in data["resources"].items()
        if r["kind"].startswith("deferred_")
    ):
        raise ValueError("Deferred coverage mismatch")
    for role, process in data["processes"].items():
        expected_stage = contract.stage_of(role, request)
        if data["stages"][role] != expected_stage:
            raise ValueError("Unregistered stage assignment")
        package, exe, node = contract.roles[role]
        expected_nodes = {node} | (
            {"/local_costmap/local_costmap"}
            if role == "controller"
            else {"/global_costmap/global_costmap"}
            if role == "planner"
            else set()
        )
        if (process["package"], process["executable"]) != (package, exe) or set(
            process["nodes"]
        ) != expected_nodes:
            raise ValueError("Unregistered process/node identity: " + role)
        if process["remappings"] != contract.expected_remaps(role, request) or process["arguments"] != (
            ["--frame-id", "map", "--child-frame-id", "odom"] if role == "map_to_odom" else []
        ):
            raise ValueError("Unregistered wiring: " + role)
        if role in EXEC_ROLES:
            if data['scope'] in ('entry@1', 'entry@2', 'entry@3'):
                from sentry_config.legacy_execution import STRUCTURAL_DEFAULTS
                from sentry_config.legacy_schema import BINDINGS, validate_value
            else:
                from sentry_config.execution import STRUCTURAL_DEFAULTS
                from sentry_config.schema import BINDINGS, validate_value

            values = process["nodes"][node]
            wanted = (
                set(STRUCTURAL_DEFAULTS[role])
                | set(BINDINGS[role])
                | (
                    {"use_sim_time"}
                    if role == "bridge" and request["entry"] == "production_sim"
                    else set()
                )
            )
            if set(values) != wanted:
                raise ValueError("Execution parameter coverage mismatch")
            for name, key in BINDINGS[role].items():
                validate_value(key, values[name])
        if stage is None or data["stages"][role] == stage:
            bind_values(process["nodes"], data["resources"], Path("."), require_bound=not inspect)
    if contract.coverage_check is not None:
        contract.coverage_check(data, request)
    if not inspect and contract.entry_policy(plan)["status"] != "supported":
        raise ValueError(
            "policy_not_supported: "
            + str([r["项目"] for r in contract.entry_policy(plan)["checks"] if not r["通过"]])
        )
    if installed:
        if request["tuning_overrides"]:
            raise ValueError("Preview overrides cannot be executed")
        if data["mode"] != "installed":
            raise ValueError("Source preview is not executable")
        inputs = Inputs()
        inputs.identity(contract.role_set(request), contract.modules)
        for key, row in inputs.snapshot.report().items():
            if data["inputs"].get(key) != row:
                raise ValueError("Installed identity changed: " + key)
        verify_references(data["resources"])
    return plan


def _runtime_config_coverage(data, request):
    """Current runtime coverage; historical @3 uses legacy_entry_v3 instead."""
    entry_contracts.v2_lio_timeout_coverage(data, request)
    processes = data['processes']
    if 'scan_gate' in processes:
        values = processes['scan_gate']['nodes']['/mapping_scan_gate']
        layout.validate_runtime_parameters('scan_gate', values)
    if 'sim_executor' in processes:
        required = {'simulation_runtime', 'simulation_body'}
        if not required <= data['resources'].keys() or any(data['resources'][key]['kind'] != 'file' for key in required):
            raise ValueError('entry@4 requires frozen simulation runtime/body resources')
        payloads = resource_payloads(data['resources'])
        layout.simulation_runtime_bytes(payloads['resources/simulation_runtime'])
        body = layout.body_profile(payloads['resources/simulation_body'])
        if request['entry'] == 'production_sim' and request['robot_radius'] < math.hypot(body['x'], body['y']) / 2:
            raise ValueError('Radius does not enclose nominal simulation body')
        values = processes['sim_executor']['nodes']['/sim_chassis_executor']
        layout.validate_runtime_parameters('sim_executor', {name: values.get(name) for name in (
            'joint_timeout_s', 'max_accel', 'publish_rate_hz')})


from . import legacy_entry_v3
entry_contracts.register(3, entry_contracts.EntryContract(
    scope='entry@3', suffix='@3', policy='readiness@1', modules=legacy_entry_v3.MODULES,
    normalize_request=legacy_entry_v3.normalize_request, role_set=legacy_entry_v3.role_set,
    expected_remaps=legacy_entry_v3.expected_remaps, inactive_parameters=legacy_entry_v3.inactive_parameters,
    default_contracts=legacy_entry_v3.default_contracts, lifecycle=legacy_entry_v3.LIFECYCLE,
    stage_of=legacy_entry_v3.stage_of, entry_policy=legacy_entry_v3._entry_policy_current,
    roles=legacy_entry_v3.ROLES, coverage_check=legacy_entry_v3._runtime_config_coverage))


def _application_coverage(data, request):
    frozen_settings(RunPlan(data))
    _runtime_config_coverage(data, request)
    from sentry_config import native_registry
    native_registry.validate_combinations({
        node.lstrip('/'): {'ros__parameters': parameters}
        for process in data['processes'].values()
        for node, parameters in process['nodes'].items()
    }, 'final entry parameters')
    for role, slot in (('point_lio', 'point_lio'), ('projection', 'mapping_projection')):
        if role in data['processes']:
            for parameters in data['processes'][role]['nodes'].values():
                native_localization.validate_parameters(slot, parameters)


entry_contracts.register(
    4,
    entry_contracts.EntryContract(
        scope="entry@4",
        suffix="@4",
        policy="readiness@2",
        modules=MODULES,
        normalize_request=normalize_request,
        role_set=role_set,
        expected_remaps=expected_remaps,
        inactive_parameters=inactive_parameters,
        default_contracts=default_contracts,
        lifecycle=LIFECYCLE,
        stage_of=stage_of,
        entry_policy=_entry_policy_current,
        roles=ROLES,
        coverage_check=_application_coverage,
    ),
)
