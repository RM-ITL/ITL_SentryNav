"""Owned launch receipts and append-only phase events, independent of immutable bundles."""
from contextlib import contextmanager
import fcntl
import json
import os
from pathlib import Path
import socket
import tempfile
import time
import uuid

from sentry_config.plan import canonical, load_bundle, receipt_roles, strict_json


def process_start(pid):
    # /proc comm can contain spaces/parentheses; split after its last ')'.
    return Path("/proc/" + str(pid) + "/stat").read_text().rsplit(")", 1)[1].split()[19]


def host_identity():
    return dict(
        host=socket.gethostname(),
        boot_id=Path("/proc/sys/kernel/random/boot_id").read_text().strip(),
        domain=os.environ.get("ROS_DOMAIN_ID", "0"),
        rmw=os.environ.get("RMW_IMPLEMENTATION", "rmw_fastrtps_cpp"),
    )


@contextmanager
def _receipt_lock(path, deadline=None):
    # Launch callbacks and the release client run in different processes.
    # Lock a stable sidecar inode; receipt.json itself is atomically replaced.
    limit = time.monotonic() + 3.0 if deadline is None else deadline
    with path.with_name(".receipt.lock").open("a+b") as stream:
        while True:
            remaining = limit - time.monotonic()
            if remaining <= 0:
                raise TimeoutError("Receipt update deadline")
            try:
                fcntl.flock(stream, fcntl.LOCK_EX | fcntl.LOCK_NB)
                break
            except BlockingIOError:
                time.sleep(min(0.01, remaining))
        try:
            yield
        finally:
            fcntl.flock(stream, fcntl.LOCK_UN)


def _write_receipt(path, data):
    temporary = None
    try:
        with tempfile.NamedTemporaryFile(
            dir=path.parent, prefix=".receipt-", suffix=".tmp", delete=False
        ) as stream:
            temporary = Path(stream.name)
            stream.write(canonical(data))
        temporary.replace(path)
    finally:
        if temporary is not None:
            temporary.unlink(missing_ok=True)


def _event_row(data, kind, fields):
    return dict(
        kind=kind,
        run_id=data["run_id"],
        monotonic_ns=time.monotonic_ns(),
        wall_time_ns=time.time_ns(),
        **fields
    )


def _append_event(path, row):
    with path.with_name("events.jsonl").open("a") as stream:
        stream.write(json.dumps(row, ensure_ascii=False) + "\n")


def _update_receipt(path, change, kind, fields, deadline=None):
    with _receipt_lock(path, deadline):
        data = strict_json(path.read_bytes())
        row = _event_row(data, kind, fields)
        change(data, row)
        # An event without a published receipt is conservatively incomplete.
        # Never publish confirmed evidence if recording its event failed.
        _append_event(path, row)
        _write_receipt(path, data)
        return data


class Attempt:
    def __init__(self, bundle, directory, stage=None):
        self.directory = Path(directory)
        self.directory.mkdir(parents=True, exist_ok=False)
        plan = load_bundle(bundle)
        self.data = dict(
            schema_version=1,
            run_id=str(uuid.uuid4()),
            bundle_root=str(Path(bundle).absolute()),
            semantic_sha256=plan.semantic_sha256,
            bundle_sha256=strict_json((Path(bundle) / "COMPLETE.json").read_bytes())[
                "bundle_sha256"
            ],
            host=host_identity(),
            stage=stage,
            phase="initial"
            if plan.document.get("request", {}).get("entry") in ("standalone_frame", "simulation", "first_trial/mapping")
            else "startup_held",
            processes={},
            release=None,
        )
        p = self.directory / "receipt.json"
        with _receipt_lock(p):
            _append_event(p, _event_row(self.data, "attempt_created", {}))
            _write_receipt(p, self.data)

    def event(self, kind, **fields):
        self.data = _update_receipt(
            self.directory / "receipt.json", lambda data, row: None, kind, fields
        )

    def started(self, role, pid, nodes):
        process = dict(pid=pid, start_ticks=process_start(pid), nodes=nodes, exited=False)

        def change(data, row):
            data["processes"][role] = process

        self.data = _update_receipt(
            self.directory / "receipt.json", change, "process_started", dict(role=role, pid=pid)
        )

    def exited(self, role, returncode):
        def change(data, row):
            if role in data["processes"]:
                data["processes"][role]["exited"] = True

        self.data = _update_receipt(
            self.directory / "receipt.json", change, "process_exited",
            dict(role=role, returncode=returncode)
        )


def verify_receipt(path, plan):
    data = strict_json(Path(path).read_bytes())
    if (
        data.get("schema_version") != 1
        or data.get("semantic_sha256") != plan.semantic_sha256
        or data.get("host") != host_identity()
    ):
        raise ValueError("Receipt identity mismatch")
    if not data.get("run_id") or not data.get("processes"):
        raise ValueError("Receipt lacks started processes")
    actual = load_bundle(data["bundle_root"])
    if actual.document["schema_version"] == 2:
        from sentry_config.resources import verify_references

        verify_references(actual.document["resources"])
    if actual.document != plan.document or strict_json(
        (Path(data["bundle_root"]) / "COMPLETE.json").read_bytes()
    )["bundle_sha256"] != data.get("bundle_sha256"):
        raise ValueError("Receipt bundle association mismatch")
    receipt_roles(plan, data)
    for role, row in data["processes"].items():
        if process_start(row["pid"]) != row["start_ticks"]:
            raise ValueError("Owned process exited/restarted")
    return data


def record_release(receipt, kind, *, deadline=None, **fields):
    path = Path(receipt)

    def change(data, row):
        if kind == "release_confirmed" and fields.get("readback") is False:
            data["release"] = dict(
                run_id=data["run_id"],
                confirmed=True,
                readback=False,
                monotonic_ns=row["monotonic_ns"],
                wall_time_ns=row["wall_time_ns"],
            )
            data["phase"] = "ready_released"
        elif kind in ("release_requested", "release_failed"):
            data["phase"] = "transition" if kind == "release_requested" else "release_failed"
            data["release"] = None

    _update_receipt(path, change, kind, fields, deadline)
