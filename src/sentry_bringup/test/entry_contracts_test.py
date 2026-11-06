"""Entry-scope isolation: current @4 and immutable @1/@2/@3 evidence.

Current plans consume the YAML application snapshot. Historical bundles retain
only their recorded coverage and frozen interpretation; relabeling a current
plan is not a substitute for a genuinely pre-upgrade fixture.
"""
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).parents[3]
sys.path[:0] = [str(ROOT / "src/sentry_config"), str(ROOT / "src/sentry_bringup")]
from sentry_bringup import entry as entry_module
from sentry_bringup import entry_contracts
from sentry_bringup.entry import compile_entry, entry_policy, validate_entry
from sentry_config.compare import compare, yaml_snapshot
from sentry_config.inspection import parameter_report
from sentry_config.plan import RunPlan, load_bundle

FIXTURE = Path(__file__).parent / "fixtures" / "entry_v1_mapping"
READ_ONLY_EFFECT = "restart_node; runtime set rejected"


@pytest.fixture(scope="module")
def mapping_plan():
    return compile_entry(
        dict(entry="first_trial/mapping", world="trial_test", robot_radius=0.22),
        workspace=ROOT,
    )


def old_bundle(version=1, kind="mapping"):
    return load_bundle(FIXTURE.with_name(f"entry_v{version}_{kind}"), allow_relocated=True)


def test_current_plan_is_entry_v4_with_frozen_application_settings(mapping_plan):
    from sentry_config.application import frozen_settings

    d = mapping_plan.document
    assert (d["entry"], d["scope"], d["policy"]) == (
        "first_trial/mapping@4", "entry@4", "readiness@2")
    assert frozen_settings(mapping_plan)['readiness']['mapping_min_ranges'] == 3
    assert d['processes']['scan_gate']['nodes']['/mapping_scan_gate']['min_valid_ranges'] == 3
    assert d["processes"]["pose_adapter"]["nodes"]["/pose_adapter"]["lio_timeout_s"] == 0.5
    validate_entry(mapping_plan, inspect=True)
    assert entry_policy(mapping_plan)["status"] == "supported"


def test_effects_are_stamped_for_the_p4_whitelist(mapping_plan):
    d = mapping_plan.document
    pose = d["processes"]["pose_adapter"]["provenance"]["/pose_adapter"]
    assert pose["lio_timeout_s"]["effect"] == READ_ONLY_EFFECT
    sensor = d["processes"]["sensor"]["provenance"]["/mid360_pipeline_node"]
    assert sensor["max_measurement_age_s"]["effect"] == READ_ONLY_EFFECT
    assert sensor["window_s"]["effect"] == READ_ONLY_EFFECT
    lio_rows = d["processes"]["point_lio"]["provenance"]["/point_lio"]["filter_size_surf"]
    assert lio_rows and all(row.get("effect") == READ_ONLY_EFFECT for row in lio_rows)
    report = parameter_report(mapping_plan, "pose_adapter", "/pose_adapter", "lio_timeout_s")
    assert report["effect"] == READ_ONLY_EFFECT and report["status"] == "explicit_input"
    lio = parameter_report(mapping_plan, "point_lio", "/point_lio", "filter_size_surf")
    assert lio["effect"] == READ_ONLY_EFFECT


def test_lio_timeout_coverage_is_versioned_not_backfilled(mapping_plan):
    for plan in (old_bundle(2), old_bundle(3), mapping_plan):
        dropped = plan.document
        del dropped["processes"]["pose_adapter"]["nodes"]["/pose_adapter"]["lio_timeout_s"]
        with pytest.raises(ValueError, match="lio_timeout_s"):
            validate_entry(RunPlan(dropped), inspect=True)
    original = old_bundle()
    assert "lio_timeout_s" not in original.document["processes"]["pose_adapter"]["nodes"]["/pose_adapter"]
    validate_entry(original, inspect=True)


def test_unknown_versions_are_rejected_without_fallback(mapping_plan):
    for key, value in (("scope", "entry@9"), ("policy", "readiness@9")):
        bad = mapping_plan.document
        bad[key] = value
        with pytest.raises(ValueError):
            validate_entry(RunPlan(bad), inspect=True)
    assert entry_contracts.contract_for("entry@1").suffix == "@1"
    with pytest.raises(ValueError, match="Unsupported entry plan scope"):
        entry_contracts.contract_for("entry@0")


def test_historical_contracts_do_not_follow_current_contract_changes(mapping_plan, monkeypatch):
    from dataclasses import replace

    current = entry_contracts.current()
    fake = replace(current, default_contracts=lambda processes: {
        **entry_module.default_contracts(processes),
        "/pose_adapter": {"invented": dict(value=1, package="x", version="0")},
    })
    monkeypatch.setitem(entry_contracts.CONTRACTS, 4, fake)
    with pytest.raises(ValueError, match="default contracts"):
        validate_entry(mapping_plan, inspect=True)
    for version in (1, 2, 3):
        validate_entry(old_bundle(version), inspect=True)


def test_v1_fixture_stays_interpretable_and_is_not_backfilled():
    old = old_bundle()
    assert (old.document["scope"], old.document["policy"]) == ("entry@1", "readiness@1")
    validate_entry(old, inspect=True)
    assert entry_policy(old)["status"] == "supported"
    with pytest.raises(ValueError, match="Unknown parameter"):
        parameter_report(old, "pose_adapter", "/pose_adapter", "lio_timeout_s")
    files = [(str(p), p.read_text()) for p in sorted((FIXTURE / "parameters").glob("*.yaml"))]
    report = compare(old, yaml_snapshot(files), evidence_level="values_only",
                     roles=["pose_adapter", "point_lio", "sensor"])
    assert report["status"] == "MATCH_IN_SCOPE" and report["exit_code"] == 0
    assert all(row["parameter"] != "lio_timeout_s" for row in report["parameters"])


def test_historical_functions_and_module_sets_stay_frozen():
    historical = old_bundle(3)
    contract = entry_contracts.contract_for("entry@3")
    assert entry_contracts.v1_entry_policy(historical) == entry_policy(historical)
    d = historical.document
    assert entry_contracts.v1_inactive_parameters(d["processes"]) == contract.inactive_parameters(d["processes"])
    assert entry_contracts.v1_default_contracts(d["processes"]) == contract.default_contracts(d["processes"])
    request = dict(d["request"])
    request.pop("bindings", None)
    assert entry_contracts.v1_normalize_request(request) == contract.normalize_request(request)
    assert entry_contracts.v1_role_set(request) == contract.role_set(request)
    for role in contract.roles:
        assert entry_contracts.v1_expected_remaps(role, request) == contract.expected_remaps(role, request)
    for version in (1, 2, 3):
        recorded = {key.removeprefix("module/") for key in old_bundle(version).document["inputs"]
                    if key.startswith("module/")}
        assert recorded == set(entry_contracts.CONTRACTS[version].modules)
    assert "sentry_config.application" not in contract.modules
    assert "sentry_config.application" in entry_contracts.current().modules
    assert "sentry_config.layout" in contract.modules
    assert "sentry_config.layout" not in entry_contracts.CONTRACTS[2].modules
    assert "sentry_config.localizationgen" not in entry_contracts.CONTRACTS[2].modules
    assert "sentry_bringup.entry_contracts" in entry_contracts.CONTRACTS[2].modules
    assert entry_contracts.V1_ROLES == contract.roles


def test_v2_fixture_stays_interpretable_without_new_scan_gate_input():
    fixture = FIXTURE.with_name('entry_v2_mapping')
    old = load_bundle(fixture, allow_relocated=True)
    validate_entry(old, inspect=True)
    assert old.document['scope'] == 'entry@2'
    assert old.document['processes']['scan_gate']['nodes']['/mapping_scan_gate'] == {}
    with pytest.raises(ValueError, match='Unknown parameter'):
        parameter_report(old, 'scan_gate', '/mapping_scan_gate', 'min_valid_ranges')
    files = [(str(p), p.read_text()) for p in sorted((fixture / 'parameters').glob('*.yaml'))]
    report = compare(old, yaml_snapshot(files), evidence_level='values_only', roles=['pose_adapter', 'point_lio', 'sensor'])
    assert report['status'] == 'MATCH_IN_SCOPE'


def test_scan_gate_coverage_does_not_reinterpret_v2(mapping_plan):
    for plan in (old_bundle(3), mapping_plan):
        changed = plan.document
        changed['processes']['scan_gate']['nodes']['/mapping_scan_gate'] = {}
        with pytest.raises(ValueError, match='min_valid_ranges'):
            validate_entry(RunPlan(changed), inspect=True)
    original = old_bundle(2)
    assert original.document['processes']['scan_gate']['nodes']['/mapping_scan_gate'] == {}
    validate_entry(original, inspect=True)


@pytest.mark.parametrize('key', ['simulation_runtime', 'simulation_body'])
def test_current_plan_requires_frozen_simulation_data(key):
    plan = compile_entry(dict(entry='production_sim', robot_radius=.42), workspace=ROOT)
    changed = plan.document
    del changed['resources'][key]
    with pytest.raises(ValueError, match='frozen simulation'):
        validate_entry(RunPlan(changed), inspect=True)


def test_nominal_constant_floor_is_historical_not_a_current_request_gate():
    request = dict(entry='production_sim', robot_radius=.30)
    with pytest.raises(ValueError, match='Radius does not enclose'):
        entry_contracts.contract_for('entry@3').normalize_request(request)
    assert entry_module.normalize_request(request)['robot_radius'] == .30
    # The selected current geometry still has to fit: accepting the request
    # must not bypass the independent check against frozen model dimensions.
    with pytest.raises(ValueError, match='Radius does not enclose'):
        compile_entry(request, workspace=ROOT)


def test_current_plan_validates_frozen_geometry_not_today_sources():
    from sentry_config.resources import resource
    plan = compile_entry(dict(entry='production_sim', robot_radius=.42), workspace=ROOT)
    changed = plan.document
    changed['resources']['simulation_body'] = resource(
        b'schema_version: 1\nnominal_520: {x: 2.0, y: 2.0}\n')
    with pytest.raises(ValueError, match='Radius does not enclose'):
        validate_entry(RunPlan(changed), inspect=True)
    changed = plan.document
    changed['resources']['simulation_runtime'] = resource(b'invalid: true\n')
    with pytest.raises(ValueError, match='runtime schema'):
        validate_entry(RunPlan(changed), inspect=True)

