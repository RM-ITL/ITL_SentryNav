"""Stage ownership and concurrent receipt updates must not attest an unowned process."""
import fcntl
import importlib
import json
import multiprocessing
import os
from pathlib import Path
import sys
import threading
import time

import pytest

ROOT = Path(__file__).parents[3]
sys.path[:0] = [str(ROOT / "src/sentry_config"), str(ROOT / "src/sentry_bringup")]
from sentry_bringup import attempt as attempts
from sentry_bringup.capture import capture
from sentry_config.compare import compare
from sentry_config.plan import RunPlan, materialize
from sentry_config.ros_yaml import parameter_type


@pytest.fixture
def staged_attempt(tmp_path):
    def process(node, values):
        return dict(package="fixture", executable="fixture", arguments=[], remappings=[],
                    provenance={}, nodes={node: values})

    plan = RunPlan(dict(
        schema_version=2, entry="fixture@1", scope="fixture", policy="fixture",
        mode="source_preview", inputs={}, unresolved=[], parent=None, resources={},
        request=dict(entry="production_sim", world="fixture", mount="inverted_520"),
        defaults={}, inactive={}, lifecycle={}, stages={"gate": "initial", "bridge": "bridge"},
        processes={"gate": process("/safety_gate", {"startup_inhibit": True, "rate": 50.0}),
                   "bridge": process("/sentry_bridge", {"rate": 50.0})},
    ))
    bundle = materialize(plan, tmp_path / "bundle")
    attempt = attempts.Attempt(bundle, tmp_path / "attempt", stage="bridge")
    attempt.started("bridge", os.getpid(), ["/sentry_bridge"])
    receipt = tmp_path / "attempt/receipt.json"
    attempts.verify_receipt(receipt, plan)
    return plan, attempt, receipt


def snapshot(plan, receipt, role):
    identity = attempts.verify_receipt(receipt, plan)
    identity["verified"] = True
    now = time.monotonic_ns()
    return dict(schema_version=1, errors=[], identity=identity, phase=identity["phase"], nodes=[
        dict(fqn=fqn, interval=dict(start_ns=now, end_ns=now, wall_start_ns=time.time_ns()),
             parameters={name: dict(type=parameter_type(value), value=value)
                         for name, value in values.items()})
        for fqn, values in plan.document["processes"][role]["nodes"].items()])


def report(plan, observed, role):
    identity = observed["identity"]
    return compare(plan, observed, roles=[role], expected_run_id=identity["run_id"],
                   expected_bundle_sha256=identity["bundle_sha256"])


@pytest.mark.parametrize("roles", [["gate"], ["gate", "bridge"], None])
def test_capture_rejects_out_of_stage_scope_before_ros(staged_attempt, monkeypatch, roles):
    plan, _, receipt = staged_attempt
    import rclpy

    def forbidden_init(*args, **options):
        pytest.fail("An unowned scope reached ROS initialization")

    monkeypatch.setattr(rclpy, "init", forbidden_init)
    observed = capture(plan, receipt=receipt, roles=roles)
    assert not observed["nodes"] and "outside the receipt stage" in observed["errors"][0]["error"]


def test_comparison_distinguishes_owned_scope_from_equal_unowned_values(staged_attempt):
    plan, _, receipt = staged_attempt
    assert report(plan, snapshot(plan, receipt, "bridge"), "bridge")["status"] == "MATCH_IN_SCOPE"
    observed = snapshot(plan, receipt, "gate")
    assert report(plan, observed, "gate")["status"] == "INCOMPLETE"
    assert compare(plan, observed, roles=["gate"], evidence_level="values_only")["status"] == "MATCH_IN_SCOPE"


@pytest.mark.parametrize("change", ["stage", "coverage", "node", "exited", "phase", "pid"])
def test_verified_flag_does_not_replace_process_evidence(staged_attempt, change):
    plan, _, receipt = staged_attempt
    observed = snapshot(plan, receipt, "bridge")
    identity = observed["identity"]
    if change == "stage":
        identity["stage"] = "unknown"
    elif change == "coverage":
        identity["processes"] = {}
    elif change == "node":
        identity["processes"]["bridge"]["nodes"] = ["/safety_gate"]
    elif change == "exited":
        identity["processes"]["bridge"]["exited"] = True
    elif change == "phase":
        observed["phase"] = "ready_released"
    else:
        identity["processes"]["bridge"]["pid"] = None
    assert report(plan, observed, "bridge")["status"] == "INCOMPLETE"


def test_receipt_verification_is_inside_the_capture_budget(staged_attempt, monkeypatch):
    plan, _, receipt = staged_attempt
    collector = importlib.import_module("sentry_bringup.capture")
    identity = attempts.verify_receipt(receipt, plan)
    now = [100.0]
    from types import SimpleNamespace

    def verify(*args):
        now[0] += 2.0
        return identity

    monkeypatch.setattr(collector, "time", SimpleNamespace(monotonic=lambda: now[0], time_ns=time.time_ns))
    monkeypatch.setattr(collector, "verify_receipt", verify)
    observed = capture(plan, receipt=receipt, roles=["bridge"], total_timeout=1.0)
    assert not observed["nodes"] and "consumed the capture budget" in observed["errors"][0]["error"]


def test_concurrent_release_preserves_process_exit(staged_attempt, monkeypatch):
    plan, attempt, receipt = staged_attempt
    canonical = attempts.canonical
    finished = threading.Event()
    errors = []
    workers = []

    def exiting():
        try:
            attempt.exited("bridge", 0)
        except BaseException as error:
            errors.append(error)
        finally:
            finished.set()

    def interleave(data):
        if data.get("phase") == "ready_released" and not workers:
            worker = threading.Thread(target=exiting, daemon=True)
            workers.append(worker)
            worker.start()
            # The old writer publishes the exit here and then loses it to the
            # stale release write. A serialized writer waits for this commit.
            finished.wait(0.2)
        return canonical(data)

    monkeypatch.setattr(attempts, "canonical", interleave)
    attempts.record_release(receipt, "release_confirmed", readback=False)
    assert workers
    workers[0].join(timeout=3)
    assert not workers[0].is_alive() and not errors, errors
    data = json.loads(receipt.read_text())
    assert data["phase"] == "ready_released" and data["processes"]["bridge"]["exited"] is True
    with pytest.raises(ValueError, match="exited"):
        attempts.verify_receipt(receipt, plan)


def _release_in_process(receipt, started):
    started.set()
    attempts.record_release(receipt, "release_confirmed", readback=False)


def test_receipt_lock_also_serializes_another_process(staged_attempt):
    _, _, receipt = staged_attempt
    context = multiprocessing.get_context("fork")
    started = context.Event()
    worker = context.Process(target=_release_in_process, args=(receipt, started))
    with receipt.with_name(".receipt.lock").open("a+b") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX)
        try:
            worker.start()
            assert started.wait(2)
            worker.join(timeout=0.2)
            assert worker.is_alive()
            assert json.loads(receipt.read_text())["phase"] == "startup_held"
        finally:
            fcntl.flock(lock, fcntl.LOCK_UN)
            worker.join(timeout=4)
            if worker.is_alive():
                worker.terminate()
                worker.join(timeout=2)
    assert worker.exitcode == 0
    assert json.loads(receipt.read_text())["phase"] == "ready_released"


def test_failed_release_cannot_reuse_an_earlier_confirmation(staged_attempt, tmp_path):
    plan, _, bridge_receipt = staged_attempt
    bundle = json.loads(bridge_receipt.read_text())["bundle_root"]
    attempt = attempts.Attempt(bundle, tmp_path / "gate_attempt", stage="initial")
    attempt.started("gate", os.getpid(), ["/safety_gate"])
    receipt = tmp_path / "gate_attempt/receipt.json"
    attempts.record_release(receipt, "release_confirmed", readback=False)
    observed = snapshot(plan, receipt, "gate")
    observed["nodes"][0]["parameters"]["startup_inhibit"]["value"] = False
    assert report(plan, observed, "gate")["status"] == "MATCH_IN_SCOPE"
    attempts.record_release(receipt, "release_failed", reason="Readback failed")
    observed = snapshot(plan, receipt, "gate")
    observed["nodes"][0]["parameters"]["startup_inhibit"]["value"] = False
    assert report(plan, observed, "gate")["status"] != "MATCH_IN_SCOPE"
