"""Independent comparison failures: types, identity, lifecycle, phases and old snapshots."""
from pathlib import Path
import sys
import json
import copy
import pytest

sys.path.insert(0, str(Path(__file__).parents[1]))
from sentry_config.plan import RunPlan
from sentry_config.compare import compare, yaml_snapshot
from sentry_config.evidence import retained_snapshot


def plan():
    return RunPlan(
        dict(
            schema_version=1,
            entry="test",
            scope="test",
            policy="test",
            mode="source_preview",
            inputs={},
            unresolved=[],
            processes={
                "gate": dict(
                    package="sentry_frame_adapter",
                    executable="safety_gate_node",
                    arguments=[],
                    remappings=[],
                    nodes={"/safety_gate": {"startup_inhibit": True, "rate": 50.0}},
                    provenance={},
                )
            },
        )
    )


def snapshot():
    return yaml_snapshot(
        [("file", "/safety_gate: {ros__parameters: {startup_inhibit: true, rate: 50.0}}")]
    )


def test_values_only_matches_but_does_not_claim_runtime_identity():
    assert compare(plan(), snapshot(), evidence_level="values_only")["status"] == "MATCH_IN_SCOPE"
    assert compare(plan(), snapshot())["status"] == "INCOMPLETE"


@pytest.mark.parametrize(
    "change,status",
    [
        ("integer", "MISMATCH"),
        ("missing", "INCOMPLETE"),
        ("duplicate", "INPUT_ERROR"),
        ("bad_type", "INPUT_ERROR"),
    ],
)
def test_type_missing_duplicate_and_invalid_evidence(change, status):
    s = snapshot()
    if change == "integer":
        s["nodes"][0]["parameters"]["rate"] = {"type": "integer", "value": 50}
    elif change == "missing":
        del s["nodes"][0]["parameters"]["rate"]
    elif change == "duplicate":
        s["nodes"] *= 2
    else:
        s["nodes"][0]["parameters"]["rate"] = {"type": "double", "value": "50"}
    assert compare(plan(), s, evidence_level="values_only")["status"] == status


def test_mismatch_not_hidden_by_missing_identity_or_other_parameter():
    s = snapshot()
    s["nodes"][0]["parameters"]["rate"]["value"] = 40.0
    del s["nodes"][0]["parameters"]["startup_inhibit"]
    r = compare(plan(), s)
    assert r["status"] == "MISMATCH" and r["errors"]


def test_release_requires_phase_evidence_from_same_run():
    p = plan()
    s = snapshot()
    s["phase"] = "ready_released"
    s["identity"] = {
        "verified": True, "run_id": "this", "semantic_sha256": p.semantic_sha256,
        "phase": "ready_released", "stage": None,
        "processes": {"gate": {"pid": 1, "start_ticks": "1", "exited": False,
                                 "nodes": ["/safety_gate"]}},
    }
    s["nodes"][0]["interval"] = {"start_ns": 1, "end_ns": 2}
    s["nodes"][0]["parameters"]["startup_inhibit"]["value"] = False
    assert compare(p, s)["status"] == "MISMATCH"
    s["identity"]["release"] = {
        "run_id": "this",
        "confirmed": True,
        "readback": False,
        "monotonic_ns": 1,
        "wall_time_ns": 1,
    }
    assert compare(p, s, expected_run_id="this")["status"] == "MATCH_IN_SCOPE"
    assert compare(p, s, expected_run_id="another")["status"] == "INCOMPLETE"
    s["clock_rewinds"] = 1
    assert compare(p, s, expected_run_id="this")["status"] == "INCOMPLETE"
    s["clock_rewinds"] = 0
    s["identity"]["release"]["run_id"] = "old"
    assert compare(p, s)["status"] != "MATCH_IN_SCOPE"


def test_old_manifest_keeps_original_attempt_and_never_reads_bag(tmp_path):
    (tmp_path / "snapshot_attempts").mkdir()
    attempt = tmp_path / "snapshot_attempts/params_safety_gate.001.yaml"
    attempt.write_text("/safety_gate: {ros__parameters: {startup_inhibit: true, rate: 50.0}}")
    (tmp_path / "params_safety_gate.yaml").write_bytes(attempt.read_bytes())
    attempt.with_suffix(".lifecycle.json").write_text(
        json.dumps({k: {"exit_code": 0, "output": "inactive [2]\n"} for k in ("before", "after")})
    )
    manifest = {
        "snapshots": {
            "params_safety_gate": {
                "退出码": 1,
                "finished_at": "later-failure",
                "retained_snapshot": {
                    "file": "params_safety_gate.yaml",
                    "attempt_file": "snapshot_attempts/params_safety_gate.001.yaml",
                    "finished_at": "original",
                },
            }
        }
    }
    path = tmp_path / "manifest.json"
    path.write_text(json.dumps(manifest))
    (tmp_path / "bag.db3").write_bytes(b"do not read")
    result = retained_snapshot(path)
    assert result["nodes"][0]["retained_finished_at"] == "original"
    assert result["nodes"][0]["lifecycle_before"] == 2 and result["errors"]
    assert compare(plan(), result)["status"] == "INCOMPLETE"
    (tmp_path / "params_safety_gate.yaml").write_text("/wrong: {ros__parameters: {rate: 50.0}}")
    assert retained_snapshot(path)["errors"][0]["kind"] == "input_error"
