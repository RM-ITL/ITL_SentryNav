"""Complete-entry contracts with independent baseline values and failure cases."""
import copy
import json
from pathlib import Path
import shutil
import sys

import pytest

ROOT = Path(__file__).parents[3]
sys.path[:0] = [str(ROOT / "src/sentry_config"), str(ROOT / "src/sentry_bringup")]
from sentry_bringup.entry import compile_entry, entry_policy, validate_entry, Inputs
from sentry_config.plan import RunPlan, materialize, load_bundle
from sentry_config.resources import bind_resource


@pytest.fixture
def workspace(tmp_path):
    root = tmp_path / "workspace"
    shutil.copytree(ROOT / "config", root / "config")
    for package, folders in {
        "sentry_localization": ["config"],
        "sentry_description": ["urdf"],
        "sentry_sensor_pipeline": ["config"],
        "sisyphus_nav": ["config", "behavior_trees"],
        "sentry_bringup": ["launch"],
    }.items():
        for folder in folders:
            shutil.copytree(
                ROOT / "src" / package / folder,
                root / "src" / package / folder,
                ignore=shutil.ignore_patterns("__pycache__"),
            )
    return root


def map_pair(path):
    path.mkdir(exist_ok=True)
    (path / "trial_test.pgm").write_bytes(b"P5\n10 10\n255\n" + bytes([254]) * 100)
    p = path / "trial_test.yaml"
    p.write_text(
        "image: trial_test.pgm\nresolution: 0.1\norigin: [0.0, 0.0, 0.0]\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n"
    )
    return p


def navigation(root, tmp_path, **kwargs):
    return compile_entry(
        dict(
            entry="first_trial/navigation",
            world="trial_test",
            robot_radius=0.42,
            map=str(map_pair(tmp_path / "map")),
            **kwargs
        ),
        workspace=root,
    )


def test_all_navigation_roles_and_costmap_parameters_survive_bundle(workspace, tmp_path):
    plan = navigation(workspace, tmp_path)
    d = plan.document
    assert len(d["processes"]) == 21 and sum(len(p["nodes"]) for p in d["processes"].values()) == 23
    assert entry_policy(plan)["status"] == "supported"
    controller = d["processes"]["controller"]["nodes"]
    assert controller["/controller_server"]["FollowPath.vx_max"] == 0.35
    assert controller["/controller_server"]["FollowPath.vx_min"] == -0.35
    assert controller["/controller_server"]["FollowPath.wz_max"] == 0.0
    assert controller["/local_costmap/local_costmap"]["robot_radius"] == 0.42
    assert controller["/local_costmap/local_costmap"]["inflation_layer.inflation_radius"] == 0.62
    assert "footprint" not in controller["/local_costmap/local_costmap"]
    assert d["defaults"]["/local_costmap/local_costmap"]["footprint"]["value"] == "[]"
    assert d["processes"]["gate"]["nodes"]["/safety_gate"]["startup_inhibit"] is True
    bundle = materialize(plan, tmp_path / "bundle")
    loaded = load_bundle(bundle)
    assert loaded.semantic_sha256 == plan.semantic_sha256
    assert (
        str(bundle / "resources/bt_navigate_w_recovery")
        in (bundle / "parameters/bt.yaml").read_text()
    )
    assert "/global_costmap/global_costmap" in (bundle / "parameters/planner.yaml").read_text()
    with pytest.raises(ValueError, match="preview"):
        validate_entry(loaded, installed=True)


@pytest.mark.parametrize("tag", ["strict", "legacy", "reject_adhesion"])
@pytest.mark.parametrize("profile", ["configured", "off", "chassis_520", "chassis_520_near"])
def test_first_trial_filter_matrix_does_not_add_execution_to_mapping(tag, profile):
    plan = compile_entry(
        dict(
            entry="first_trial/mapping",
            world="trial_test",
            robot_radius=0.22,
            tag_filter=tag,
            self_filter=profile,
        ),
        workspace=ROOT,
    )
    assert len(plan.document["processes"]) == 12
    assert not {"adapter", "gate", "bridge", "controller"} & plan.document["processes"].keys()
    assert (
        plan.document["processes"]["point_lio"]["nodes"]["/point_lio"][
            "preprocess.mid360_tag_filter"
        ]
        == tag
    )
    assert entry_policy(plan)["status"] == "supported"


@pytest.mark.parametrize('limit', [.30, .60, 1.20])
def test_configured_limits_are_not_rejected_by_historical_policy(workspace, tmp_path, limit):
    p = workspace / "config/profiles/first_trial.yaml"
    p.write_text(p.read_text().replace("0.35", str(limit)))
    plan = navigation(workspace, tmp_path)
    assert entry_policy(plan)['status'] == 'supported'
    assert plan.document['processes']['gate']['nodes']['/safety_gate']['max_planar_speed_mps'] == limit
    assert plan.document['processes']['controller']['nodes']['/controller_server']['FollowPath.vx_max'] == limit
    validate_entry(plan)


@pytest.mark.parametrize(
    "entry,timeout", [("standalone_frame", 0.5), ("simulation", 0.5), ("production_sim", 0.2)]
)
def test_independent_timeout_and_deferred_resource_contract(entry, timeout, tmp_path):
    plan = compile_entry(dict(entry=entry, robot_radius=0.42), workspace=ROOT)
    assert (
        plan.document["processes"]["adapter"]["nodes"]["/cmd_vel_adapter"]["cmd_vel_timeout_s"]
        == timeout
    )
    if entry == "simulation":
        assert (
            plan.document["processes"]["gate"]["nodes"]["/safety_gate"]["max_planar_speed_mps"]
            == -1.0
        )
    if entry == "production_sim":
        assert set(plan.document["unresolved"]) == {"resource:pty", "resource:map_yaml"}
        validate_entry(plan, stage="initial")
        with pytest.raises(ValueError, match="Unbound"):
            validate_entry(plan, stage="bridge")
        bound = bind_resource(
            plan,
            "pty",
            path="/dev/pts/123",
            producer="sim_production_fixture",
            evidence={"test": True},
        )
        assert bound.document["parent"] == plan.semantic_sha256
        assert plan.document["resources"]["pty"]["kind"] == "deferred_device"
        with pytest.raises(ValueError):
            bind_resource(
                bound,
                "pty",
                path="/dev/pts/124",
                producer="sim_production_fixture",
                evidence={"test": True},
            )
        mapped = bind_resource(
            bound,
            "map_yaml",
            path=map_pair(tmp_path / "map"),
            producer="sim_production_fixture",
            evidence={"baseline": [0.0, 0.0, 0.0]},
        )
        assert not mapped.document["unresolved"]
        validate_entry(mapped)


def test_missing_role_wrong_wiring_and_wrong_stage_fail(workspace, tmp_path):
    plan = navigation(workspace, tmp_path)
    for mutation in ("role", "wire", "stage"):
        d = plan.document
        if mutation == "role":
            del d["processes"]["livox"]
        elif mutation == "wire":
            d["processes"]["gate"]["remappings"][0][1] = "/cmd_vel"
        else:
            d["stages"]["bridge"] = "navigation"
        with pytest.raises(ValueError):
            validate_entry(RunPlan(d))


def test_installed_nav_sidecar_rejects_stale_output(tmp_path, monkeypatch):
    from ament_index_python.packages import get_package_share_directory

    root = tmp_path / "sisyphus_nav"
    shutil.copytree(get_package_share_directory("sisyphus_nav"), root)
    inputs = Inputs()
    monkeypatch.setattr(inputs, "share", lambda _: root)
    inputs.nav("nav2_params_terrain_static.yaml")
    p = root / "config/nav2_params_terrain_static.yaml"
    p.write_text(p.read_text() + "\n# stale output identity\n")
    inputs = Inputs()
    monkeypatch.setattr(inputs, "share", lambda _: root)
    with pytest.raises(ValueError, match="provenance"):
        inputs.nav("nav2_params_terrain_static.yaml")


def test_installed_factory_snapshot_tamper_rejected(tmp_path, monkeypatch):
    import hashlib

    from ament_index_python.packages import get_package_share_directory

    root = tmp_path / "sisyphus_nav"
    shutil.copytree(get_package_share_directory("sisyphus_nav"), root)

    def load():
        inputs = Inputs()
        monkeypatch.setattr(inputs, "share", lambda _: root)
        return inputs.nav("nav2_params_terrain_static.yaml")

    load()  # baseline passes

    # 1) Fragment bytes changed without manifest update.
    fragment = root / "factory_sources/common.yaml"
    original = fragment.read_bytes()
    fragment.write_bytes(original.replace(b"controller_frequency: 30.0",
                                          b"controller_frequency: 99.0"))
    with pytest.raises(ValueError, match="snapshot fragment mismatch"):
        load()

    # 2) Fragment + manifest + sidecar rewritten consistently from the edited
    #    bytes (as if recomposed): the unchanged artifact still rejects the replay.
    from sentry_config import nav2gen
    from sentry_config.plan import InputSnapshot

    manifest_path = root / "factory_sources/manifest.json"
    manifest_raw = manifest_path.read_bytes()
    manifest = json.loads(manifest_raw)
    manifest["fragments"]["common.yaml"] = hashlib.sha256(fragment.read_bytes()).hexdigest()
    manifest_path.write_text(json.dumps(manifest, sort_keys=True, indent=2) + "\n")
    sidecar_path = root / "config/provenance/nav2_params_terrain_static.yaml.json"
    sidecar_raw = sidecar_path.read_bytes()
    side_document = json.loads(sidecar_raw)
    snapshot = InputSnapshot()
    sources = {name: "tampered/" + name + ".yaml" for name in nav2gen.FRAGMENTS}
    for name in nav2gen.FRAGMENTS:
        snapshot.read("tampered/" + name + ".yaml", root / "factory_sources" / (name + ".yaml"))
    recomposed = nav2gen.compose(snapshot, "terrain_static", sources=sources,
                                 identity=side_document["generator_sha256"])
    side_document["sources"] = recomposed.sources
    side_document["histories"] = recomposed.histories
    sidecar_path.write_text(json.dumps(side_document, sort_keys=True, indent=2) + "\n")
    with pytest.raises(ValueError, match="differs from functional sources|differs from frozen factory sources"):
        load()
    fragment.write_bytes(original)
    manifest_path.write_bytes(manifest_raw)
    sidecar_path.write_bytes(sidecar_raw)

    # 3) Manifest generator identity rewritten.
    manifest["generator_identity"] = "0" * 64
    manifest_path.write_text(json.dumps(manifest, sort_keys=True, indent=2) + "\n")
    with pytest.raises(ValueError, match="snapshot identity mismatch"):
        load()
    manifest_path.write_bytes(manifest_raw)


def test_installed_nav_sidecar_replay_rejected(tmp_path, monkeypatch):
    from ament_index_python.packages import get_package_share_directory

    root = tmp_path / "sisyphus_nav"
    shutil.copytree(get_package_share_directory("sisyphus_nav"), root)
    sidecar = root / "config/provenance/nav2_params_terrain_static.yaml.json"
    original = sidecar.read_bytes()
    document = json.loads(original)
    document["sources"]["common.yaml"] = "0" * 64
    sidecar.write_text(json.dumps(document, sort_keys=True, indent=2) + "\n")
    inputs = Inputs()
    monkeypatch.setattr(inputs, "share", lambda _: root)
    with pytest.raises(ValueError, match="provenance does not match"):
        inputs.nav("nav2_params_terrain_static.yaml")
    sidecar.write_bytes(original)


def test_repeated_resource_preparation_has_stable_semantic_identity(workspace, tmp_path):
    first = navigation(workspace, tmp_path)
    second = navigation(workspace, tmp_path)
    assert first.semantic_sha256 == second.semantic_sha256
    description = first.document["processes"]["description"]["nodes"]["/robot_state_publisher"][
        "robot_description"
    ]
    assert "sentry_xacro_" not in description
    materialize(first, tmp_path / "first_bundle")
    materialize(second, tmp_path / "second_bundle")
    assert (
        load_bundle(tmp_path / "first_bundle").semantic_sha256
        == load_bundle(tmp_path / "second_bundle").semantic_sha256
    )


def test_unknown_missing_key_cannot_be_promoted_to_inactive(workspace, tmp_path):
    plan = navigation(workspace, tmp_path)
    data = plan.document
    data["inactive"]["/controller_server"]["invented_gain"] = "not_declared"
    with pytest.raises(ValueError, match="inactive"):
        validate_entry(RunPlan(data), inspect=True)


def test_full_source_override_is_traced_and_never_executable(workspace, tmp_path):
    plan = navigation(
        workspace,
        tmp_path,
        tuning_overrides={
            "execution.command_timeout_s": 0.15,
            "execution.adapter.publish_rate_hz": 37.0,
            "execution.gate.publish_rate_hz": 43.0,
        },
    )
    data = plan.document
    assert data["processes"]["adapter"]["nodes"]["/cmd_vel_adapter"]["publish_rate_hz"] == 37.0
    assert data["processes"]["gate"]["nodes"]["/safety_gate"]["publish_rate_hz"] == 43.0
    for role in ("adapter", "gate", "bridge"):
        p = data["processes"][role]
        node = next(iter(p["nodes"]))
        assert p["nodes"][node]["cmd_vel_timeout_s"] == 0.15
        assert p["provenance"][node]["cmd_vel_timeout_s"]["history"][-1]["layer"] == "override"
    with pytest.raises(ValueError):
        validate_entry(plan, installed=True)
    baseline = navigation(workspace, tmp_path)
    unused = navigation(workspace, tmp_path, tuning_overrides={"localization.gicp.num_threads": 8})
    assert unused.semantic_sha256 == baseline.semantic_sha256
