"""Versioned resource references and immutable late binding; no device allocation."""
import base64
import copy
import re
from pathlib import Path

from .plan import canonical, sha256, stable_read, fields


def resource(raw=None, *, path="", kind="file", producer=""):
    return dict(
        kind=kind,
        path=str(path),
        producer=producer,
        sha256=sha256(raw) if raw is not None else "",
        content=base64.b64encode(raw).decode() if raw is not None and kind == "file" else "",
    )


def validate_resources(resources):
    if type(resources) is not dict:
        raise ValueError("Invalid resource table")
    for key, r in resources.items():
        if not re.fullmatch("[a-z][a-z0-9_]*", key):
            raise ValueError("Invalid resource ID")
        fields(r, "kind path producer sha256 content", "resource " + key)
        if any(type(v) is not str for v in r.values()):
            raise ValueError("Invalid resource fields")
        if r["kind"] == "file":
            raw = base64.b64decode(r["content"], validate=True)
            if sha256(raw) != r["sha256"] or r["path"]:
                raise ValueError("Resource content hash/path mismatch")
        elif r["kind"] == "reference":
            if (
                not Path(r["path"]).is_absolute()
                or not re.fullmatch("[0-9a-f]{64}", r["sha256"])
                or r["content"]
            ):
                raise ValueError("Invalid reference resource")
        elif r["kind"] == "device":
            if not r["path"].startswith("/dev/") or r["content"] or r["sha256"]:
                raise ValueError("Invalid device resource")
        elif r["kind"] in ("deferred_device", "deferred_map"):
            if not r["producer"] or r["path"] or r["sha256"] or r["content"]:
                raise ValueError("Invalid deferred resource")
        else:
            raise ValueError("Unsupported resource kind")


def resource_payloads(resources):
    return {
        "resources/" + key: base64.b64decode(r["content"])
        for key, r in resources.items()
        if r["kind"] == "file"
    }


def bind_values(value, resources, root, *, require_bound=False):
    if type(value) is dict:
        return {
            k: bind_values(v, resources, root, require_bound=require_bound)
            for k, v in value.items()
        }
    if type(value) is list:
        return [bind_values(v, resources, root, require_bound=require_bound) for v in value]
    if type(value) is str and value.startswith("resource://"):
        key = value[len("resource://") :]
        if key not in resources:
            raise ValueError("Missing resource: " + key)
        r = resources[key]
        if r["kind"].startswith("deferred_"):
            if require_bound:
                raise ValueError("Unbound resource: " + key)
            return value
        return str(Path(root) / "resources" / key) if r["kind"] == "file" else r["path"]
    return value


def verify_references(resources):
    for key, r in resources.items():
        if r["kind"] == "reference" and sha256(stable_read(r["path"])) != r["sha256"]:
            raise ValueError("Referenced resource changed: " + key)


def bind_resource(plan, key, *, path, producer, evidence):
    from .plan import RunPlan

    data = plan.document
    r = data["resources"].get(key)
    if r is None or not r["kind"].startswith("deferred_") or r["producer"] != producer:
        raise ValueError("Unknown, already bound, or wrong-producer resource")
    if not evidence or type(evidence) is not dict:
        raise ValueError("Binding requires producer evidence")
    if r["kind"] == "deferred_device":
        if not re.fullmatch(r"/dev/pts/[0-9]+", str(path)):
            raise ValueError("Simulation device must be an allocated PTY")
        bound = resource(path=path, kind="device", producer=producer)
    else:
        from .map_validation import validate_map_pair

        pair = validate_map_pair(Path(path), Path(path).with_suffix(".pgm").name)
        bound = resource(
            stable_read(path), path=Path(path).resolve(), kind="reference", producer=producer
        )
        image = Path(pair["image_path"])
        data["resources"]["map_image"] = resource(
            stable_read(image), path=image.resolve(), kind="reference", producer=producer
        )
    data["resources"][key] = bound
    data["parent"] = plan.semantic_sha256
    data["request"].setdefault("bindings", {})[key] = copy.deepcopy(evidence)
    data["unresolved"] = [x for x in data["unresolved"] if x != "resource:" + key]
    return RunPlan(data)
