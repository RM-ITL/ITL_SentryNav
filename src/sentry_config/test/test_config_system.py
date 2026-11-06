"""Independent migration baseline, strict failures, provenance and generation (no ROS)."""
import copy
import json
from pathlib import Path
import shutil
import subprocess
import sys

import pytest
import yaml

PACKAGE = Path(__file__).parents[1]
WORKSPACE = PACKAGE.parents[1]
sys.path.insert(0, str(PACKAGE))
from sentry_config.core import ConfigRepository, diff, resolve, typed_equal
from sentry_config.cli import check, generate
from sentry_config.navigation import VALIDATION_OUTPUT, radius_rewrites, validation_parameters
from sentry_config.schema import BINDINGS, SPECS, parse_text


@pytest.fixture
def root(tmp_path):
    target = tmp_path / "workspace"
    (target / 'config').mkdir(parents=True)
    shutil.copy2(PACKAGE / 'test/fixtures/tuning_v2.yaml', target / 'config/tuning.yaml')
    path = target / VALIDATION_OUTPUT
    path.parent.mkdir(parents=True)
    shutil.copy2(WORKSPACE / VALIDATION_OUTPUT, path)
    return target


def mutate(path, function):
    document = yaml.safe_load(path.read_text())
    function(document)
    path.write_text(yaml.safe_dump(document))


def test_pre_migration_numeric_defaults_are_unchanged():
    config = resolve("competition", WORKSPACE / "config")
    assert config.node_parameters("adapter") == dict(cmd_vel_timeout_s=.2, spin_timeout_s=.2,
                                                    tf_timeout_s=.5, publish_rate_hz=50.)
    assert config.node_parameters("gate") == dict(cmd_vel_timeout_s=.2, health_timeout_s=1.,
        terrain_timeout_s=.3, recovery_hold_s=.5, publish_rate_hz=50.,
        max_planar_speed_mps=-1., max_angular_speed_radps=-1.)
    assert config.node_parameters("bridge") == dict(cmd_vel_timeout_s=.2, baudrate=115200,
        status_rate_hz=20., gimbal_rate_hz=100., chassis_tx_rate_hz=50., gimbal_tx_rate_hz=100.,
        decision_tx_rate_hz=20., gimbal_cmd_timeout_s=.2, decision_timeout_s=.5,
        uplink_timeout_s=.5, shoot_state_timeout_s=.5)
    assert config.node_parameters("pose_adapter") == dict(divergence_max_speed_mps=5.,
        divergence_speed_hits=2, divergence_max_abs_z_m=3., divergence_max_range_m=100.,
        divergence_latch=True)
    assert config.node_parameters("gicp") == dict(num_threads=4, num_neighbors=10,
        global_leaf_size=.25, registered_leaf_size=.25, max_dist_sq=1.,
        max_correction_translation=1., max_correction_rotation=.5, registration_timeout=3.,
        registration_rate_hz=2., transform_publish_rate_hz=20., max_iterations=10)
    assert config.values["navigation.inflation_padding_m"] == .2
    assert resolve("standalone_frame", WORKSPACE / "config").values["execution.command_timeout_s"] == .5
    first = resolve("first_trial", WORKSPACE / "config")
    assert first.node_parameters("gate")["max_planar_speed_mps"] == .35
    assert first.node_parameters("gate")["max_angular_speed_radps"] == 0.
    assert typed_equal(validation_parameters(first), yaml.safe_load((WORKSPACE / VALIDATION_OUTPUT).read_text()))
    assert typed_equal(first.values, resolve("production_sim", WORKSPACE / "config").values)


def test_every_key_has_effect_units_and_real_consumers():
    config = resolve("first_trial", WORKSPACE / "config")
    assert set(config.values) == set(SPECS)
    for key in config.values:
        explanation = config.explain(key)
        assert explanation["unit"] and explanation["effect"] and explanation["targets"]
        assert explanation["history"][-1]["file"].endswith(".yaml")
    assert len(config.explain("execution.command_timeout_s")["targets"]) == 3


def test_shared_timeout_override_reaches_three_stages_with_source_history():
    config = resolve("first_trial", WORKSPACE / "config", {"execution.command_timeout_s": .15})
    for group in ("adapter", "gate", "bridge"):
        assert config.node_parameters(group)["cmd_vel_timeout_s"] == .15
    history = config.explain("execution.command_timeout_s")["history"]
    assert [(row["value"], row["layer"]) for row in history] == [(.2, "module"), (.15, "override")]
    assert resolve("first_trial", WORKSPACE / "config").values["execution.command_timeout_s"] == .2


def test_inheritance_and_source_only_diffs(root):
    key = "execution.gate.max_planar_speed_mps"
    first = resolve("first_trial", root / "config")
    assert [row["value"] for row in first.history[key]] == [-1., .35]
    override = resolve("first_trial", root / "config", {key: .35})
    changes = diff(first, override)
    assert len(changes) == 1 and changes[0]["source_changed"] and not changes[0]["value_changed"]
    assert not typed_equal(True, 1) and not typed_equal(0, 0.)


@pytest.mark.parametrize("profile,key,value", [
    ("first_trial", "execution.command_timeout_s", .15),
    ("first_trial", "localization.gicp.num_threads", 8),
    ("standalone_frame", "execution.adapter.publish_rate_hz", 37.),
    ("production_sim", "execution.gate.max_planar_speed_mps", .6),
])
def test_profiles_accept_known_values_without_the_old_key_allowlist(root, profile, key, value):
    def update(document):
        section = document["profiles"][profile]["values"]
        parts = key.split(".")
        for part in parts[:-1]:
            section = section.setdefault(part, {})
        section[parts[-1]] = value

    mutate(root / "config/tuning.yaml", update)
    result = resolve(profile, root / "config")
    assert typed_equal(result.values[key], value)
    assert result.history[key][-1]["layer"] == profile
    # Resolution does not claim that an inactive component (e.g. GICP in
    # lio_only) was started. Adopted consumers are reported by the entry plan.


def test_runtime_profile_inheritance_cannot_silently_change_consumers(root):
    path = root / "config/tuning.yaml"
    mutate(path, lambda doc: doc["profiles"]["first_trial"].update(extends="standalone_frame"))
    with pytest.raises(ValueError, match="must extend"):
        resolve("first_trial", root / "config")


@pytest.mark.parametrize("key,value", [
    ("execution.command_timeout_s", True), ("execution.command_timeout_s", 1),
    ("execution.command_timeout_s", -.1), ("execution.command_timeout_s", float("nan")),
    ("execution.gate.max_planar_speed_mps", -.5), ("execution.adapter.publish_rate_hz", 0.),
    ("execution.adapter.publish_rate_hz", float("inf")),
    ("execution.adapter.publish_rate_hz", 1e12), ("execution.adapter.publish_rate_hz", 1e-100),
    ("execution.bridge.baudrate", 12345), ("localization.gicp.num_neighbors", 2),
    ("localization.gicp.max_iterations", 0), ("localization.gicp.registration_timeout", "3.0"),
    ("localization.gicp.num_threads", 2.), ("localization.gicp.num_threads", 2**31),
    ("localization.gicp.num_threads", 10**400), ("localization.gicp.num_threads", -(10**400)),
    ("localization.pose_adapter.divergence_latch", 0),
    ("execution.command_timout_s", .2),
])
def test_bad_override_types_bounds_and_unknown_keys_fail(key, value):
    with pytest.raises(ValueError):
        resolve("first_trial", WORKSPACE / "config", {key: value})


@pytest.mark.parametrize("key,value", [
    ("execution.gate.max_planar_speed_mps", .2),
    ("execution.gate.max_angular_speed_radps", .1),
    ("navigation.validation.angular_speed_radps", .1),
    ("navigation.validation.yaw_goal_tolerance_rad", 3.),
])
def test_operating_values_do_not_inherit_historical_cross_parameter_approval(key, value):
    result = resolve("first_trial", WORKSPACE / "config", {key: value})
    assert typed_equal(result.values[key], value)
    assert result.history[key][-1]["layer"] == "override"


@pytest.mark.parametrize("suffix", ["command_timeout_s: .nan", "command_timeout_s: true",
                                      "command_timeout_s: 1", "typo_timeout_s: 0.2"])
def test_yaml_uses_same_contract_as_override(root, suffix):
    path = root / "config/tuning.yaml"
    text = path.read_text().replace("command_timeout_s: 0.2", suffix)
    path.write_text(text)
    with pytest.raises(ValueError):
        resolve(root=root / "config")


def test_duplicate_and_empty_yaml_keys_are_not_silently_merged(root):
    path = root / "config/tuning.yaml"
    original = path.read_text()
    path.write_text(original.replace("command_timeout_s: 0.2", "command_timeout_s: 0.2\n    command_timeout_s: 0.3"))
    with pytest.raises(ValueError, match="unique"):
        resolve(root=root / "config")
    path.write_text(original.replace("command_timeout_s: 0.2", "command_timeout_s: {}"))
    with pytest.raises(ValueError, match="Empty"):
        resolve(root=root / "config")


def test_profile_cycle_unknown_field_and_missing_tuning_rejected(root):
    path = root / "config/tuning.yaml"
    mutate(path, lambda doc: doc["profiles"]["competition"].update(extends="first_trial"))
    with pytest.raises(ValueError, match="cycle"):
        resolve("first_trial", root / "config")
    mutate(path, lambda doc: doc["profiles"]["first_trial"].update(extneds="competition"))
    with pytest.raises(ValueError, match="unknown fields"):
        resolve("first_trial", root / "config")
    path.unlink()
    with pytest.raises(OSError):
        resolve(root=root / "config")


@pytest.mark.parametrize("name", ["../competition", "/absolute", "first-trial", "", True])
def test_profile_names_cannot_escape_config_root(name):
    with pytest.raises(ValueError):
        resolve(name, WORKSPACE / "config")


def test_missing_keys_incomplete_validation_and_schema_version_rejected(root):
    path = root / "config/tuning.yaml"
    original = path.read_text()
    mutate(path, lambda doc: doc["defaults"]["execution"].pop("command_timeout_s"))
    with pytest.raises(ValueError, match="Missing tuning keys"):
        resolve(root=root / "config")
    path.write_text(original)
    mutate(path, lambda doc: doc["profiles"]["first_trial"]["values"]["navigation"]["validation"].pop("progress_radius_m"))
    with pytest.raises(ValueError, match="Incomplete"):
        resolve("first_trial", root / "config")
    mutate(path, lambda doc: doc.update(schema_version=True))
    with pytest.raises(ValueError, match="schema_version"):
        resolve(root=root / "config")


def test_installed_lookup_never_falls_back_to_source(tmp_path, monkeypatch):
    import sentry_config.core as core
    monkeypatch.setattr(core, "installed_config_root", lambda: tmp_path / "missing")
    with pytest.raises(OSError):
        core.resolve()
    assert core.resolve(root=WORKSPACE / "config").values


def test_resolution_session_snapshots_files_without_process_global_cache(root):
    repository = ConfigRepository(root / "config")
    old = repository.resolve()
    path = root / "config/tuning.yaml"
    mutate(path, lambda doc: doc["defaults"]["execution"].update(command_timeout_s=.3))
    assert repository.resolve().values == old.values
    fresh = ConfigRepository(root / "config").resolve()
    assert fresh.values["execution.command_timeout_s"] == .3
    assert fresh.files["tuning.yaml"] != old.files["tuning.yaml"]


def test_generation_preserves_unchanged_bytes_and_detects_drift(root):
    path = root / VALIDATION_OUTPUT
    initial = path.read_bytes()
    assert not generate(root, write=True) and path.read_bytes() == initial
    profile = root / "config/tuning.yaml"
    mutate(profile, lambda doc: doc["profiles"]["first_trial"]["values"]["navigation"]["validation"].update(xy_goal_tolerance_m=.12))
    assert generate(root) == [VALIDATION_OUTPUT]
    assert not check(root)["passed"]
    assert not generate(root, write=True)
    assert check(root)["passed"]
    assert yaml.safe_load(path.read_text())["controller_server"]["ros__parameters"]["xy_only_goal_checker"]["xy_goal_tolerance"] == .12
    assert generate(root) == []


def test_radius_derivation_uses_shared_padding_and_keeps_larger_inflation(root):
    document = yaml.safe_load((WORKSPACE / "src/sisyphus_nav/config/nav2_params_terrain_static.yaml").read_text())
    original = copy.deepcopy(document)
    rewrites, trace = radius_rewrites(document, .42, resolve(root=root / "config"))
    for costmap in ("local_costmap", "global_costmap"):
        prefix = f"{costmap}.{costmap}.ros__parameters."
        assert float(rewrites[prefix + "inflation_layer.inflation_radius"]) == pytest.approx(.62)
        assert trace[costmap]["padding"]["history"][-1]["file"] == "tuning.yaml"
        assert trace[costmap]["padding"]["history"][-1]["key"] == "defaults.navigation.inflation_padding_m"
    assert typed_equal(document, original)
    document["local_costmap"]["local_costmap"]["ros__parameters"]["inflation_layer"]["inflation_radius"] = .9
    config = resolve(root=root / "config", overrides={"navigation.inflation_padding_m": .3})
    _, trace = radius_rewrites(document, .42, config)
    assert trace["local_costmap"]["inflation_radius"] == .9
    assert trace["global_costmap"]["inflation_radius"] == pytest.approx(.72)


@pytest.mark.parametrize("raw", ["nan", "inf", "true", "-0.1", ""])
def test_cli_parser_rejects_invalid_shared_timeout(raw):
    with pytest.raises(ValueError):
        parse_text("execution.command_timeout_s", raw)


def test_cli_is_read_only_json_and_rejects_typo(root):
    command = ["bash", str(WORKSPACE / "nav.sh"), "params"]
    result = subprocess.run(command + ["show", "--workspace", str(root), "--json"],
                            text=True, capture_output=True, timeout=10)
    assert result.returncode == 0, result.stderr
    value = json.loads(result.stdout)
    assert value["values"]["execution.command_timeout_s"] == .2
    assert "not a live" in value["boundary"]
    result = subprocess.run(command + ["show", "--workspace", str(root), "--set", "execution.typo=.1"],
                            text=True, capture_output=True, timeout=10)
    assert result.returncode != 0 and "Unknown tuning key" in result.stderr
    assert not (root / "outputs").exists()


def test_installed_tuning_and_resolver_bytes_must_match_source(root):
    shutil.copytree(PACKAGE / "sentry_config", root / "src/sentry_config/sentry_config")
    prefix = root / "install/sentry_config"
    shutil.copytree(root / "config", prefix / "share/sentry_config/config")
    python_relative = "local/lib/python3.10/dist-packages"
    shutil.copytree(root / "src/sentry_config/sentry_config", prefix / python_relative / "sentry_config")
    hook = prefix / "share/sentry_config/environment/pythonpath.dsv"
    hook.parent.mkdir(parents=True)
    hook.write_text("prepend-non-duplicate;PYTHONPATH;" + python_relative + "\n")
    target = root / "install/sisyphus_nav/share/sisyphus_nav/config" / Path(VALIDATION_OUTPUT).name
    target.parent.mkdir(parents=True)
    shutil.copy2(root / VALIDATION_OUTPUT, target)
    assert check(root, installed=True)["passed"]
    module = prefix / "share/sentry_config/config/tuning.yaml"
    original = module.read_bytes()
    module.write_text(module.read_text() + "# different installation\n")
    assert not check(root, installed=True)["passed"]
    module.write_bytes(original)
    code = prefix / python_relative / "sentry_config/core.py"
    code.write_text(code.read_text() + "# stale code\n")
    assert not check(root, installed=True)["passed"]


def test_all_declared_group_bindings_are_schema_keys():
    for group in BINDINGS.values():
        assert set(group.values()) <= SPECS.keys()
