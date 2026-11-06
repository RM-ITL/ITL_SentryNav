"""Pure typed, scoped parameter comparison. No discovery, SQLite, defaults, or writes."""
import yaml
from .plan import receipt_roles
from .ros_yaml import parameter_type, parse

EXIT_CODES = {"MATCH_IN_SCOPE": 0, "MISMATCH": 2, "INCOMPLETE": 3, "INPUT_ERROR": 4}


def yaml_snapshot(files):
    nodes = []
    errors = []
    for identifier, text in files:
        try:
            parsed = parse(text)
            if "/**" in parsed:
                raise ValueError("Observed evidence requires exact FQN")
            for fqn, values in parsed.items():
                nodes.append(
                    dict(
                        fqn=fqn,
                        parameters={
                            k: dict(type=parameter_type(v), value=v) for k, v in values.items()
                        },
                        lifecycle_before=None,
                        lifecycle_after=None,
                        interval=None,
                        source=identifier,
                    )
                )
        except (ValueError, TypeError, yaml.YAMLError) as error:
            errors.append(dict(kind="input_error", source=identifier, error=str(error)))
    return dict(schema_version=1, nodes=nodes, errors=errors, identity={}, phase="unknown")


def compare(
    plan,
    snapshot,
    *,
    evidence_level="run_attested",
    roles=None,
    expected_run_id=None,
    expected_bundle_sha256=None
):
    if evidence_level not in ("run_attested", "values_only"):
        raise ValueError("Unknown evidence level")
    data = plan.document
    selected = set(roles or data["processes"])
    if not selected or not selected <= data["processes"].keys():
        raise ValueError("Unknown/empty scope")
    expected = {
        node: values
        for role, p in data["processes"].items()
        if role in selected
        for node, values in p["nodes"].items()
    }
    for node, values in data.get("defaults", {}).items():
        if node in expected:
            for name, row in values.items():
                expected[node].setdefault(name, row["value"])
    if type(snapshot) is not dict:
        snapshot = {}
    errors = snapshot.get("errors", [])
    if type(errors) is not list or any(type(e) is not dict for e in errors):
        errors = [dict(kind="input_error", error="Invalid error table")]
    errors = list(errors)
    rows = []
    observed = {}
    if snapshot.get("clock_rewinds", 0):
        errors.append(dict(kind="incomplete", error="Clock rewind invalidates phase/time evidence"))
    if (
        type(snapshot.get("schema_version")) is not int
        or snapshot.get("schema_version") != 1
        or type(snapshot.get("nodes")) is not list
    ):
        errors.append(dict(kind="input_error", error="Unsupported snapshot schema"))
        node_rows = []
    else:
        node_rows = snapshot["nodes"]
    for node in node_rows:
        if (
            type(node) is not dict
            or type(node.get("fqn")) is not str
            or type(node.get("parameters")) is not dict
        ):
            errors.append(dict(kind="input_error", error="Invalid observed node"))
            continue
        fqn = node["fqn"]
        if fqn in observed:
            errors.append(dict(kind="input_error", node=fqn, error="Duplicate observed FQN"))
        observed[fqn] = node
    identity = snapshot.get("identity", {})
    if type(identity) is not dict:
        errors.append(dict(kind="input_error", error="Invalid identity"))
        identity = {}
    if evidence_level == "run_attested":
        if (
            identity.get("semantic_sha256") != plan.semantic_sha256
            or identity.get("verified") is not True
            or not expected_run_id
            or identity.get("run_id") != expected_run_id
            or expected_bundle_sha256 is not None
            and identity.get("bundle_sha256") != expected_bundle_sha256
        ):
            errors.append(dict(kind="incomplete", error="Missing/wrong runtime identity"))
        try:
            owned = receipt_roles(plan, identity)
            if not selected <= owned:
                raise ValueError("Requested roles are outside the receipt stage: "
                                 + ", ".join(sorted(selected - owned)))
        except ValueError as error:
            errors.append(dict(kind="incomplete", error=str(error)))
        if snapshot.get("phase") != identity.get("phase"):
            errors.append(dict(kind="incomplete", error="Snapshot/receipt phase mismatch"))
    phase = snapshot.get("phase", "unknown")
    for node, values in expected.items():
        obs = observed.get(node, {})
        if evidence_level == "run_attested":
            if not obs.get("interval"):
                errors.append(
                    dict(kind="incomplete", node=node, error="Missing observation interval")
                )
            else:
                interval = obs["interval"]
                if (
                    type(interval) is dict
                    and type(interval.get("start_ns")) is int
                    and "end_ns" not in interval
                ):
                    errors.append(
                        dict(kind="incomplete", node=node, error="Observation did not finish")
                    )
                elif (
                    type(interval) is not dict
                    or type(interval.get("start_ns")) is not int
                    or type(interval.get("end_ns")) is not int
                    or interval["end_ns"] < interval["start_ns"]
                ):
                    errors.append(
                        dict(kind="input_error", node=node, error="Invalid observation interval")
                    )
            if data.get("lifecycle", {}).get(node) and (
                obs.get("lifecycle_before") not in (2, 3)
                or obs.get("lifecycle_after") not in (2, 3)
            ):
                errors.append(
                    dict(
                        kind="incomplete", node=node, error="Lifecycle not configured before/after"
                    )
                )
        for name, value in values.items():
            actual = obs.get("parameters", {}).get(name)
            inactive = data.get("inactive", {}).get(node, {}).get(name)
            if inactive:
                if evidence_level == "run_attested" and (
                    not obs or name not in obs.get("undeclared", [])
                ):
                    errors.append(
                        dict(
                            kind="incomplete",
                            node=node,
                            parameter=name,
                            error="Inactive/undeclared contract lacks observed absence",
                        )
                    )
                rows.append(
                    dict(
                        node=node,
                        parameter=name,
                        status="inactive",
                        reason=inactive,
                        expected=value,
                        actual=actual,
                    )
                )
                continue
            # Resource paths are compared against their recorded materialized binding.
            if isinstance(value, str) and value.startswith("resource://"):
                from .resources import bind_values

                root = identity.get("bundle_root")
                if root:
                    value = bind_values(value, data["resources"], root)
                else:
                    rows.append(
                        dict(
                            node=node,
                            parameter=name,
                            status="unresolved",
                            expected=value,
                            actual=actual,
                        )
                    )
                    continue
            if name == "startup_inhibit" and phase == "ready_released":
                event = identity.get("release") or {}
                if type(event) is not dict:
                    errors.append(dict(kind="input_error", node=node, error="Invalid release evidence"))
                    event = {}
                if (
                    event.get("run_id") == identity.get("run_id")
                    and event.get("confirmed") is True
                    and event.get("readback") is False
                ):
                    value = False
                    interval = obs.get("interval") or {}
                    if (
                        type(event.get("monotonic_ns")) is not int
                        or type(event.get("wall_time_ns")) is not int
                        or interval.get("start_ns", -1) < event["monotonic_ns"]
                        or interval.get("wall_start_ns", event["wall_time_ns"])
                        < event["wall_time_ns"]
                    ):
                        errors.append(
                            dict(
                                kind="incomplete",
                                node=node,
                                error="Phase event is missing time or crosses/rewinds the observation",
                            )
                        )
                else:
                    errors.append(
                        dict(
                            kind="incomplete",
                            node=node,
                            error="Release phase lacks confirmed evidence",
                        )
                    )
            elif (
                name == "startup_inhibit"
                and evidence_level == "run_attested"
                and phase != "startup_held"
                and not (
                    phase == "initial"
                    and data.get("request", {}).get("entry") in ("standalone_frame", "simulation")
                )
            ):
                errors.append(
                    dict(kind="incomplete", node=node, error="Unknown/transition startup phase")
                )
            state = "missing"
            if actual is not None:
                try:
                    kind = parameter_type(actual["value"])
                    if actual["type"] != kind:
                        state = "invalid"
                    elif kind != parameter_type(value):
                        state = "type_mismatch"
                    else:
                        state = "match" if actual["value"] == value else "different"
                except (KeyError, ValueError, TypeError):
                    state = "invalid"
            rows.append(
                dict(node=node, parameter=name, status=state, expected=value, actual=actual)
            )
    mismatch = any(r["status"] in ("different", "type_mismatch") for r in rows)
    invalid = any(r["status"] == "invalid" for r in rows) or any(
        e.get("kind") == "input_error" for e in errors
    )
    incomplete = bool(errors) or any(r["status"] in ("missing", "unresolved") for r in rows)
    status = (
        "INPUT_ERROR"
        if invalid
        else "MISMATCH"
        if mismatch
        else "INCOMPLETE"
        if incomplete
        else "MATCH_IN_SCOPE"
    )
    return dict(
        status=status,
        exit_code=EXIT_CODES[status],
        evidence_level=evidence_level,
        scope=sorted(selected),
        parameters=rows,
        errors=errors,
        coverage=dict(
            required=sum(r["status"] != "inactive" for r in rows),
            inactive=sum(r["status"] == "inactive" for r in rows),
            observed=sum(r["actual"] is not None for r in rows),
            extra_nodes=sorted(set(observed) - set(expected)),
            extra_parameters={
                n: sorted(set(v["parameters"]) - set(expected.get(n, {})))
                for n, v in observed.items()
            },
        ),
        boundary="Scoped parameter evidence, not readiness, continuous validity, or proof that a plugin used the value.",
    )
