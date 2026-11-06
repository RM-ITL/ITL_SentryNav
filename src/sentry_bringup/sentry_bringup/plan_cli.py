"""Plan, explain, compare and explicit bounded capture. Query paths do not initialize ROS."""
import argparse
import json
from pathlib import Path
import sys

import yaml
from sentry_config.cli import _overrides, add_format_arguments, output_format
from sentry_config.data import configuration_info
from sentry_config.inspection import parameter_report, print_parameter, print_plan
from sentry_config.plan import load_bundle, materialize, strict_json
from sentry_config.compare import compare, yaml_snapshot
from .execution_plan import compile_execution, policy_report, validate_execution
from .entry import compile_entry, entry_policy, validate_entry, coverage_report, ENTRIES


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest="command", required=True)
    plan = commands.add_parser("plan")
    plan.add_argument("--scope", choices=["execution", "entry"])
    plan.add_argument("--entry", choices=ENTRIES)
    plan.add_argument("--installed", action="store_true")
    plan.add_argument("--config", type=Path, help="explicit tuning@2/@3 data or modular @4 entry; installed complete entries only")
    plan.add_argument("--workspace", type=Path)
    plan.add_argument("--set", action="append", default=[])
    plan.add_argument("--bench", action="store_true")
    plan.add_argument("--output", type=Path)
    add_format_arguments(plan)
    for key in ("world", "device", "tag-filter", "self-filter", "map", "mount"):
        plan.add_argument("--" + key)
    plan.add_argument("--robot-radius", type=float)
    plan.add_argument("--startup-timeout", dest="startup_timeout_s", type=float)
    plan.add_argument("--legacy-validation", action=argparse.BooleanOptionalAction, default=None)
    explain = commands.add_parser("explain")
    explain.add_argument("--plan", type=Path, required=True)
    add_format_arguments(explain)
    explain.add_argument("--role", help="exact process role for native parameter lookup")
    explain.add_argument("--node", help="exact node FQN; required together with role/parameter")
    explain.add_argument("--parameter", help="exact native ROS parameter name")
    diff = commands.add_parser("compare")
    diff.add_argument("--plan", type=Path, required=True)
    diff.add_argument("--snapshot", type=Path, action="append", required=True)
    diff.add_argument("--values-only", action="store_true")
    diff.add_argument("--role", action="append")
    diff.add_argument("--output", type=Path)
    diff.add_argument(
        "--receipt", type=Path, help="Expected run identity, independent of the observed snapshot"
    )
    capture = commands.add_parser("capture")
    capture.add_argument("--plan", type=Path, required=True)
    capture.add_argument("--receipt", type=Path)
    capture.add_argument("--output", type=Path, required=True)
    capture.add_argument("--timeout", type=float, default=3.0)
    capture.add_argument("--total-timeout", type=float, default=60.0)
    capture.add_argument("--role", action="append")
    args = parser.parse_args(argv)
    format_name = output_format(args, parser, "json") if args.command in ("plan", "explain") else "json"
    if args.command == "explain":
        selectors = (args.role, args.node, args.parameter)
        if any(value is not None for value in selectors) and not all(selectors):
            parser.error("native lookup requires --role, --node and --parameter together")
    try:
        if args.command in ("compare", "capture"):
            result = load_bundle(args.plan, allow_relocated=args.command == "compare")
            if result.document["schema_version"] == 2:
                validate_entry(result, inspect=True)
            else:
                validate_execution(result)
            if args.command == "capture":
                if args.output.exists():
                    raise ValueError("Capture output already exists")
                # Reserve ownership and retain an explicit incomplete record
                # even if this worker is terminated before it can finish.
                with args.output.open("x") as stream:
                    json.dump(
                        dict(
                            schema_version=1,
                            nodes=[],
                            identity={},
                            phase="unknown",
                            errors=[
                                dict(kind="incomplete", error="Capture in progress or interrupted")
                            ],
                        ),
                        stream,
                    )
                from .capture import capture as collect

                snapshot = collect(
                    result,
                    receipt=args.receipt,
                    timeout=args.timeout,
                    total_timeout=args.total_timeout,
                    roles=args.role,
                )
                temporary = args.output.with_suffix(args.output.suffix + ".new")
                with temporary.open("x") as stream:
                    stream.write(
                        json.dumps(snapshot, ensure_ascii=False, indent=2, allow_nan=False) + "\n"
                    )
                temporary.replace(args.output)
                return 3 if snapshot["errors"] else 0
            if any(p.suffix not in (".json", ".yaml", ".yml") for p in args.snapshot):
                raise ValueError(
                    "Only explicit parameter YAML/JSON evidence is supported; no bag databases"
                )
            if len(args.snapshot) == 1 and args.snapshot[0].suffix == ".json":
                snapshot = strict_json(args.snapshot[0].read_bytes())
                if "snapshots" in snapshot:
                    from sentry_config.evidence import retained_snapshot

                    snapshot = retained_snapshot(args.snapshot[0])
            else:
                snapshot = yaml_snapshot([(str(p), p.read_text()) for p in args.snapshot])
            receipt = strict_json(args.receipt.read_bytes()) if args.receipt else {}
            report = compare(
                result,
                snapshot,
                evidence_level="values_only" if args.values_only else "run_attested",
                roles=args.role,
                expected_run_id=receipt.get("run_id"),
                expected_bundle_sha256=strict_json((args.plan / "COMPLETE.json").read_bytes())[
                    "bundle_sha256"
                ],
            )
            if result.document["schema_version"] == 2:
                report["policy"] = entry_policy(result)
            encoded = json.dumps(report, ensure_ascii=False, indent=2, allow_nan=False)
            if args.output:
                with args.output.open("x") as stream:
                    stream.write(encoded + "\n")
            print(encoded)
            return report["exit_code"]
        if args.command == "explain":
            result = load_bundle(args.plan, allow_relocated=True)
        else:
            if args.config is not None and not args.installed:
                parser.error("--config requires the installed compiler")
            if args.installed and (args.workspace is not None or args.set):
                parser.error("--installed cannot mix source/preview overrides")
            if not args.installed and args.workspace is None:
                parser.error("source preview requires --workspace")
            if args.entry or args.scope == "entry":
                if not args.entry or args.bench or args.scope == "execution":
                    parser.error(
                        "entry plans require --entry and cannot mix --bench/--scope execution"
                    )
                request = {
                    key: getattr(args, key)
                    for key in (
                        "entry",
                        "world",
                        "device",
                        "tag_filter",
                        "self_filter",
                        "map",
                        "mount",
                        "robot_radius",
                        "legacy_validation",
                        "startup_timeout_s",
                    )
                    if getattr(args, key) is not None
                }
                result = compile_entry(
                    dict(request, tuning_overrides=_overrides(args.set)),
                    workspace=None if args.installed else args.workspace,
                    config_file=args.config,
                )
            else:
                result = compile_execution(
                    config_root=None if args.installed else args.workspace / "config",
                    overrides=_overrides(args.set),
                    bench=args.bench,
                    config_file=args.config,
                )
            if args.output:
                materialize(result, args.output)
        full = result.document["schema_version"] == 2
        if full:
            validate_entry(result, inspect=True)
        else:
            validate_execution(result)
        policy = entry_policy(result) if full else policy_report(result)
        relocated = (
            args.command == "explain"
            and full
            and Path(
                strict_json((args.plan / "COMPLETE.json").read_bytes())["bound_root"]
            ).resolve()
            != args.plan.resolve()
        )
        support = (
            "executable"
            if full
            and result.document["mode"] == "installed"
            and not relocated
            and not result.document["unresolved"]
            and policy["status"] == "supported"
            else "template"
            if full and result.document["unresolved"]
            else "inspect_only_entry"
        )
        report = dict(
            plan=result.document,
            semantic_sha256=result.semantic_sha256,
            policy=policy,
            support=support,
            coverage=coverage_report(result) if full else {"unresolved": result.document["unresolved"]},
            configuration=configuration_info(result.document),
            boundary="Explicit launch inputs; not live parameter/readiness or physical safety evidence.",
        )
        if args.command == "explain" and args.role:
            report["parameter"] = parameter_report(result, args.role, args.node, args.parameter)
        if format_name == "json":
            print(json.dumps(report, ensure_ascii=False, indent=2, allow_nan=False))
        elif "parameter" in report:
            print_parameter(report["parameter"])
            print("入口策略: " + policy["status"] + " | 支持级别: " + support)
        else:
            print_plan(report)
        return 0
    except (OSError, ValueError, RuntimeError, KeyError, TypeError, yaml.YAMLError) as error:
        if args.command == "compare":
            report = dict(status="INPUT_ERROR", exit_code=4, errors=[dict(error=str(error))])
            print(json.dumps(report, ensure_ascii=False))
            return 4
        print("Plan error: " + str(error), file=sys.stderr)
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
