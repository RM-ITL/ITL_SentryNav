"""Strict retained parameter-snapshot adapter. Never inventories or opens bag databases."""
from pathlib import Path
import re
from .plan import strict_json, stable_read
from .compare import yaml_snapshot


def retained_snapshot(manifest_path):
    manifest_path = Path(manifest_path)
    root = manifest_path.parent.resolve()
    document = strict_json(stable_read(manifest_path))
    rows = document.get("snapshots")
    if type(rows) is not dict:
        raise ValueError("Manifest has no snapshots table")
    result = dict(schema_version=1, nodes=[], errors=[], identity={}, phase="unknown")

    def within(relative):
        p = root / relative
        if not p.resolve().is_relative_to(root) or p.is_symlink():
            raise ValueError("Evidence path escapes manifest directory")
        return p

    for name, row in rows.items():
        if not name.startswith("params_"):
            continue
        retained = row.get("retained_snapshot")
        if not retained:
            result["errors"].append(
                dict(kind="incomplete", source=name, error="No retained snapshot")
            )
            continue
        try:
            if retained["file"] != name + ".yaml" or not re.fullmatch(
                re.escape(name) + r"\.[0-9]+\.yaml", Path(retained["attempt_file"]).name
            ):
                raise ValueError("Only named parameter YAML attempts may be read")
            destination = within(retained["file"])
            attempt = within(retained["attempt_file"])
            if stable_read(destination) != stable_read(attempt):
                raise ValueError("Retained/attempt bytes differ")
            observed = yaml_snapshot([(str(attempt), stable_read(attempt).decode())])
            if len(observed["nodes"]) != 1:
                raise ValueError("Expected one observed FQN per attempt")
            node = observed["nodes"][0]
            if name != "params_" + node["fqn"].lstrip("/").replace("/", "_"):
                raise ValueError("Wrong FQN in retained attempt")
            metadata = attempt.with_suffix(".lifecycle.json")
            if metadata.exists():
                state = strict_json(stable_read(metadata))
                for source, target in [
                    ("before", "lifecycle_before"),
                    ("after", "lifecycle_after"),
                ]:
                    entry = state.get(source, {})
                    match = re.fullmatch(
                        r"(inactive|active) \[([23])\]\s*", entry.get("output", "")
                    )
                    if entry.get("exit_code") == 0 and match:
                        node[target] = int(match.group(2))
                node["legacy_interval"] = state
            node["retained_finished_at"] = retained.get("finished_at")
            result["nodes"] += observed["nodes"]
            result["errors"] += observed["errors"]
            if row.get("退出码") != 0:
                result["errors"].append(
                    dict(
                        kind="incomplete",
                        source=name,
                        error="Latest attempt failed; retained earlier evidence preserved",
                    )
                )
        except (OSError, ValueError, KeyError, TypeError) as error:
            result["errors"].append(dict(kind="input_error", source=name, error=str(error)))
    return result
