"""A plan mismatch or stale post-capture readiness must never call release."""
import copy
import importlib.util
import json
from pathlib import Path
import sys
from types import SimpleNamespace
import pytest
import yaml

ROOT = Path(__file__).parents[3]
sys.path.insert(0, str(ROOT / "scripts"))
spec = importlib.util.spec_from_file_location("planned_trial", ROOT / "scripts/new_sentry_trial.py")
trial = importlib.util.module_from_spec(spec)
spec.loader.exec_module(trial)
FROZEN_APPLICATION = yaml.safe_load((Path(__file__).parent / 'fixtures/application_test.yaml').read_text())


@pytest.mark.parametrize("failure", ["capture", "compare", "fresh_health", "fresh_timeout", None])
def test_release_requires_capture_match_and_fresh_health(tmp_path, monkeypatch, failure):
    calls = []

    class Process:
        def __init__(self, code=None, timed_out=False):
            self.returncode = code
            self.timed_out=timed_out

        def poll(self):
            return self.returncode

        def wait(self,timeout):
            if self.timed_out:raise trial.subprocess.TimeoutExpired(['check'],timeout)
            return self.returncode

    child = Process()

    def report(path, passed=True):
        Path(path).write_text(
            json.dumps({"软件预检通过": passed, "检查": [{"项目": "fixture", "通过": passed, "详情": {}}]})
        )

    def popen(command, **kwargs):
        if command[0] == "stack":
            return child
        if Path(command[-1]).name=='readiness_after_parameters.json':
            calls.append('fresh_health')
            report(command[-1],failure!='fresh_health')
            return Process(1 if failure=='fresh_health' else 0,failure=='fresh_timeout')
        report(command[-1])
        return Process(0)

    def run(command, **kwargs):
        action = (
            "capture"
            if "capture" in command
            else "compare"
            if "compare" in command
            else "fresh_health"
        )
        calls.append(action)
        if action == "fresh_health":
            report(command[-1], failure != "fresh_health")
        return SimpleNamespace(returncode=1 if action == failure else 0)

    def guard(release=False, receipt=None, **options):
        calls.append("release" if release else "guard")
        if release:
            child.returncode = 0

    monkeypatch.setattr(trial.subprocess, "Popen", popen)
    monkeypatch.setattr(trial.subprocess, "run", run)
    monkeypatch.setattr(trial, "stop", lambda process, grace_s: None)
    monkeypatch.setattr(trial, "ros_guard_and_release", guard)
    plan = {"配置": {}, "启动": ["stack"], "预检": ["check"], "固定计划": str(tmp_path / "bundle"),
            "application": copy.deepcopy(FROZEN_APPLICATION)}
    trial.run_plan(plan, "navigation", tmp_path, 60.0)
    assert ("release" in calls) is (failure is None)
    if failure is None:
        assert calls == ["guard", "capture", "compare", "fresh_health", "release"]


@pytest.mark.parametrize("overrun", ["readiness", "capture", "compare", "fresh_health", "map"])
def test_startup_deadline_survives_every_pre_release_step(tmp_path, monkeypatch, overrun):
    clock = SimpleNamespace(now=100.0)
    calls = []
    map_checks = []

    class Process:
        def __init__(self, code=None, fresh=False):
            self.returncode = code
            self.fresh = fresh

        def poll(self):
            return self.returncode

        def wait(self, timeout):
            if self.fresh and overrun == "fresh_health":
                clock.now = 160.0
            return self.returncode

    child = Process()

    def popen(command, **options):
        if command[0] == "stack":
            return child
        fresh = Path(command[-1]).name == "readiness_after_parameters.json"
        Path(command[-1]).write_text(json.dumps({"软件预检通过": True, "检查": [
            {"项目": "fixture", "通过": True, "详情": {}}]}))
        if not fresh and overrun == "readiness":
            clock.now = 161.0
        return Process(0, fresh)

    def run(command, **options):
        action = "capture" if "capture" in command else "compare"
        calls.append(action)
        assert 0 < options["timeout"] <= 160.0-clock.now
        if action == overrun:
            clock.now = 161.0
        return SimpleNamespace(returncode=0)

    def guard(release=False, **options):
        calls.append("release" if release else "guard")
        if release:
            child.returncode = 0

    def map_check(plan):
        map_checks.append(True)
        if len(map_checks) == 3 and overrun == "map":
            clock.now = 161.0

    monkeypatch.setattr(trial, "time", SimpleNamespace(monotonic=lambda: clock.now, sleep=lambda _: None))
    monkeypatch.setattr(trial.subprocess, "Popen", popen)
    monkeypatch.setattr(trial.subprocess, "run", run)
    monkeypatch.setattr(trial, "verify_planned_map", map_check)
    monkeypatch.setattr(trial, "ros_guard_and_release", guard)
    monkeypatch.setattr(trial, "stop", lambda process, grace_s: None)
    plan = {"配置": {}, "启动": ["stack"], "预检": ["check"], "固定计划": str(tmp_path / "bundle"),
            "application": copy.deepcopy(FROZEN_APPLICATION)}
    assert trial.run_plan(plan, "navigation", tmp_path, 60.0) == 1
    assert "release" not in calls
    report = json.loads((tmp_path / "trial.json").read_text())
    assert not report["启动保持已解除"] and "预算" in report["错误"]


@pytest.mark.parametrize("failure", ["discovery", "service", "readback", "cancelled", None])
def test_release_service_and_readback_share_startup_deadline(monkeypatch, failure):
    import rclpy
    import sentry_bringup.attempt

    clock = SimpleNamespace(now=100.0, cancelled=False)
    calls = []
    events = []
    waits = []

    class Future:
        def __init__(self, service):
            self.service = service

        def done(self):
            return True

        def exception(self):
            return None

        def result(self):
            return (SimpleNamespace(result=SimpleNamespace(successful=True))
                    if self.service == "set" else SimpleNamespace(
                        values=[SimpleNamespace(type=1, bool_value=False)]))

    class Client:
        def __init__(self, service):
            self.service = service

        def wait_for_service(self, timeout_sec):
            waits.append(timeout_sec)
            assert 0 < timeout_sec <= 101.0-clock.now
            if self.service == "set":
                if failure == "discovery":
                    clock.now = 101.0
                elif failure == "cancelled":
                    clock.cancelled = True
            return True

        def call_async(self, request):
            assert clock.now < 101.0 and not clock.cancelled
            calls.append(self.service)
            return Future(self.service)

    def spin(node, future, timeout_sec):
        waits.append(timeout_sec)
        assert 0 < timeout_sec <= 101.0-clock.now
        if ((future.service == "set" and failure == "service")
                or (future.service == "get" and failure == "readback")):
            clock.now = 101.0

    node = SimpleNamespace(
        create_client=lambda kind, path: Client("set" if "set_parameters" in path else "get"),
        destroy_node=lambda: None,
    )
    monkeypatch.setattr(trial, "time", SimpleNamespace(monotonic=lambda: clock.now))
    monkeypatch.setattr(trial, "verify_install_prefix", lambda *args: None)
    monkeypatch.setattr(rclpy, "init", lambda **options: None)
    monkeypatch.setattr(rclpy, "create_node", lambda name: node)
    monkeypatch.setattr(rclpy, "shutdown", lambda: None)
    monkeypatch.setattr(rclpy, "spin_until_future_complete", spin)
    monkeypatch.setattr(sentry_bringup.attempt, "record_release",
                        lambda receipt, kind, **fields: events.append(kind))
    options = dict(release=True, receipt="receipt.json", deadline=101.0,
                   cancelled=lambda: clock.cancelled,
                   settings=copy.deepcopy(FROZEN_APPLICATION['startup']))
    if failure is None:
        trial.ros_guard_and_release(**options)
        assert calls == ["set", "get"]
        assert events == ["release_requested", "release_service_succeeded", "release_confirmed"]
    else:
        with pytest.raises(RuntimeError, match="预算|中断"):
            trial.ros_guard_and_release(**options)
        assert "release_confirmed" not in events and events[-1] == "release_failed"
        assert calls == ([] if failure in ("discovery", "cancelled") else
                         ["set"] if failure == "service" else ["set", "get"])
    assert waits and max(waits) <= 1.0
