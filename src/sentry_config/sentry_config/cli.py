"""Read-only inspection and explicit generation; never sends ROS commands or opens a device."""
import argparse
import json
from pathlib import Path
import sys

import yaml

from .core import BOUNDARY, ConfigRepository, diff, load_yaml, typed_equal
from .data import TuningSource, require_installed_compiler
from .plan import InputSnapshot
from .navigation import VALIDATION_OUTPUT, radius_rewrites, validation_parameters
from .schema import SPECS, parse_text


def generate(workspace, write=False):
    workspace = Path(workspace)
    config = ConfigRepository(workspace / "config").resolve("first_trial")
    expected = validation_parameters(config)
    path = workspace / VALIDATION_OUTPUT
    if path.is_file() and typed_equal(load_yaml(path.read_text()), expected):
        return []
    if not write:
        return [VALIDATION_OUTPUT]
    content = ("# Generated from config/tuning.yaml#profiles.first_trial; use nav.sh params generate.\n"
               "# Structural XY-only checker contract is in sentry_config/navigation.py.\n")
    content += yaml.safe_dump(expected, sort_keys=False, allow_unicode=True)
    temporary = path.with_suffix(".yaml.tmp")
    temporary.write_text(content)
    temporary.replace(path)
    return []


def check(workspace, installed=False, install_base=None):
    workspace = Path(workspace)
    source_root = workspace / "config"
    repository = ConfigRepository(source_root)
    checks = []
    inactive = [str(source_root / name) for name in (("modules",) if repository.version >= 4 else ("modules", "profiles"))
                if (source_root / name).exists() or (source_root / name).is_symlink()]
    for name in sorted(repository.profiles):
        config = repository.resolve(name)
        checks.append(dict(name="tuning.profile." + name, passed=True,
                           value_sha256=config.report()["value_sha256"]))
    stale = generate(workspace)
    checks.append(dict(name="tuning.validation_generated", passed=not stale, stale_outputs=stale))
    source_files = set(repository._hashes)
    if repository.version >= 4 or (source_root / 'resources.yaml').is_file():
        from .layout import load_layout, component_defaults, COMPONENT_FILES, check_runtime_sources
        layout = load_layout(source_root)
        component_defaults(source_root)
        check_runtime_sources(source_root)
        checks.append(dict(name='configuration.component_contracts', passed=True))
        source_files.update(layout['assets'].values())
        source_files.update(p for paths in layout['nav2_fragments'].values() for p in paths)
        source_files.update(COMPONENT_FILES.values())
        source_files.add('resources.yaml')
    if installed:
        prefix = Path(install_base) if install_base is not None else workspace / "install"
        installed_root = prefix / "sentry_config/share/sentry_config/config"
        inactive.extend(str(installed_root / name) for name in (("modules",) if repository.version >= 4 else ("modules", "profiles"))
                        if (installed_root / name).exists() or (installed_root / name).is_symlink())
        for relative in sorted(source_files):
            source = source_root / relative
            target = installed_root / relative
            checks.append(dict(name="tuning.installed." + relative,
                               passed=target.is_file() and source.read_bytes() == target.read_bytes(),
                               source=str(source), installed=str(target)))
        validation = prefix / "sisyphus_nav/share/sisyphus_nav/config" / Path(VALIDATION_OUTPUT).name
        checks.append(dict(name="tuning.installed.validation", passed=validation.is_file() and
                           validation.read_bytes() == (workspace / VALIDATION_OUTPUT).read_bytes(),
                           installed=str(validation)))
        # The source CLI must not suggest equivalence while launch still imports an old resolver.
        hook = prefix / "sentry_config/share/sentry_config/environment/pythonpath.dsv"
        python_paths = []
        if hook.is_file():
            for line in hook.read_text().splitlines():
                fields = line.split(";")
                if len(fields) == 3 and fields[1] == "PYTHONPATH":
                    python_paths.append(prefix / "sentry_config" / fields[2] / "sentry_config")
        checks.append(dict(name="tuning.installed.pythonpath", passed=len(python_paths) == 1,
                           hook=str(hook)))
        python_root = python_paths[0] if len(python_paths) == 1 else prefix / "missing-pythonpath"
        for source in sorted((workspace / "src/sentry_config/sentry_config").glob("*.py")):
            target = python_root / source.name
            checks.append(dict(name="tuning.installed.resolver." + source.name,
                               passed=target.is_file() and source.read_bytes() == target.read_bytes(),
                               installed=str(target)))
    return dict(passed=all(row["passed"] for row in checks), checks=checks, boundary=BOUNDARY,
                active_config="tuning.yaml", inactive_legacy_artifacts=inactive)


def check_explicit(source, compiler_prefix):
    """Active schema and factory consistency are different checks; neither is readiness."""
    from ament_index_python.packages import get_package_prefix

    checks = [dict(name="tuning.active.profile." + name, passed=True,
                   value_sha256=source.resolve(name).report()["value_sha256"])
              for name in source.repository.profiles]
    factory = TuningSource(source.snapshot)
    changes = {}
    for name in factory.repository.profiles:
        original = factory.resolve(name)
        if name in source.repository.profiles:
            changes[name] = [row for row in diff(original, source.resolve(name)) if row["value_changed"]]
    nav_prefix = Path(get_package_prefix("sisyphus_nav")).resolve()
    checks.append(dict(name="tuning.installed.same_install_base",
                       passed=nav_prefix.parent == compiler_prefix.parent))
    path = nav_prefix / "share/sisyphus_nav/config" / Path(VALIDATION_OUTPUT).name
    factory_artifact = load_yaml(source.snapshot.read("factory/validation", path).decode())
    checks.append(dict(name="tuning.factory.validation_generated", passed=typed_equal(
        factory_artifact, validation_parameters(factory.resolve("first_trial")))))
    inactive_names = ("modules",) if factory.repository.version >= 4 else ("modules", "profiles")
    return dict(passed=all(row["passed"] for row in checks), checks=checks,
                active_config=str(source.path),
                inactive_legacy_artifacts=[str(factory.path.parent / name) for name in inactive_names
                    if (factory.path.parent / name).exists() or (factory.path.parent / name).is_symlink()],
                factory_default=dict(identity=factory.report("installed"), differences=changes,
                                     validation_artifact=str(path),
                                     active_values_must_equal_factory=False),
                implementation={key: value for key, value in source.snapshot.report().items()
                                if key.startswith("module/")},
                boundary="Active tuning schema and installed parser/factory checks only; use a complete plan "
                         "for executable/plugin identity and independent entry policy. Not live/READY.")


def add_format_arguments(parser):
    parser.add_argument("--json", action="store_true", help="machine-readable output (legacy alias)")
    parser.add_argument("--format", choices=("text", "json"), help="explicit output format; defaults unchanged")


def output_format(args, parser, default):
    if args.json and args.format == "text":
        parser.error("--json cannot be combined with --format text")
    return "json" if args.json else args.format or default


def explain_text(result):
    row = result["parameter"]
    print(f"{row['key']} = {row['value']!r} [{row['unit']}] | {result['profile']}")
    doc = row["documentation"]
    if result["origin"] == "explicit_file":
        identity = result["configuration"]
        editing = (Path(identity['path']) if doc['file'] == 'tuning.yaml' else
                   Path(identity['path']).parent / doc['file'])
        print(f"维护源: {editing}#{doc['key']}")
        print(f"显式编辑源: {editing}:{doc['line']}")
        print(f"入口: {identity['resolved_path']} | 源 SHA256: {doc['sha256']}")
        print("数据修改无需重建配置包；必须重新生成计划并冷启动，不修改已冻结 bundle。")
    else:
        print(f"维护源: config/{doc['file']}#{doc['key']}")
        print(f"{'安装副本（勿编辑）' if result['origin'] == 'installed' else '编辑源'}: "
              f"{result['config_root']}/{doc['file']}:{doc['line']}")
        if result["origin"] == "installed":
            print("实际编辑源不在安装资源中；修改对应源码并重建，不编辑 install/。")
    if doc["excerpt"]:
        print(doc["excerpt"])
    if doc["yaml_line"]:
        print(doc["yaml_line"].strip())
    print(f"类型: {row['type']} | 生效: {row['effect']}")
    if row["type"] == "bool":
        print("约束: YAML true/false（严格布尔类型）")
    else:
        print(f"约束: {'>' if row['exclusive_min'] else '>='} {row['minimum']}"
              + (f"; <= {row['maximum']}" if row["maximum"] is not None else "")
              + (f"; choices={row['choices']}" if row["choices"] else ""))
    print("消费者（是否启用须查入口计划）: " + ", ".join(row["targets"]))
    if row["note"]:
        print("契约: " + row["note"])
    print("覆盖链: " + " -> ".join(f"{r['file']}#{r['key']}={r['value']!r}" for r in row["history"]))
    print("只读配置解释；没有运行观察，不代表 live/READY。")
    if "radius_derivation" in result:
        print(json.dumps(result["radius_derivation"], indent=2, ensure_ascii=False))


def _overrides(items):
    result = {}
    for item in items:
        if "=" not in item:
            raise ValueError("--set expects logical.key=value")
        key, text = item.split("=", 1)
        if key in result:
            raise ValueError("Repeated explicit override: " + key)
        result[key] = parse_text(key, text)
    return result


def main(argv=None, workspace=None):
    parser = argparse.ArgumentParser(description=__doc__)
    subparsers = parser.add_subparsers(dest="command", required=True)
    for command in ("show", "explain", "diff", "check", "generate"):
        sub = subparsers.add_parser(command)
        sub.add_argument("--workspace", type=Path)
        add_format_arguments(sub)
        if command != "generate":
            sub.add_argument("--installed", action="store_true", help="read/check isolated installed resources, not source")
            sub.add_argument("--config", type=Path, help="explicit tuning@2/@3 data or modular @4 entry with installed parser; no source/set mixing")
            sub.add_argument("--install-base", type=Path)
        if command in ("show", "explain", "diff"):
            sub.add_argument("--profile", default="first_trial")
            sub.add_argument("--set", action="append", default=[], metavar="KEY=VALUE",
                             help="preview an explicit typed override; DOES NOT apply it")
        if command in ("show", "explain"):
            sub.add_argument("--robot-radius", type=float, help="also explain the existing radius/inflation derivation")
            sub.add_argument("--nav2-file", type=Path, help="input for radius explanation; default terrain_static YAML")
        if command == "show":
            sub.add_argument("--group", choices=("execution", "localization", "navigation"))
        elif command == "explain":
            sub.add_argument("key")
        elif command == "diff":
            sub.add_argument("--against", default="competition", help="baseline profile in the same config root")
    convert = subparsers.add_parser("convert", help="explicit offline legacy directory conversion")
    convert.add_argument("--legacy-root", type=Path, required=True)
    convert.add_argument("--output", type=Path, required=True)
    add_format_arguments(convert)
    args = parser.parse_args(argv)
    format_name = output_format(args, parser, "json" if args.command == "explain" else "text")
    active_source = None
    try:
        if getattr(args, "config", None) is not None:
            if (not args.installed or args.workspace is not None or getattr(args, "set", None)
                    or args.install_base is not None or getattr(args, "nav2_file", None) is not None):
                parser.error("--config requires --installed; cannot mix --workspace/--set/--install-base/--nav2-file")
            snapshot = InputSnapshot()
            compiler_prefix = require_installed_compiler(snapshot)
            active_source = TuningSource(snapshot, config_file=args.config)
        if args.command != "convert":
            args.workspace = Path(args.workspace or workspace or Path.cwd())
        if getattr(args, "install_base", None) is not None and not args.installed:
            parser.error("--install-base requires --installed")
        if getattr(args, "nav2_file", None) is not None and args.robot_radius is None:
            parser.error("--nav2-file requires --robot-radius")
        if args.command == "convert":
            from .migration import convert_legacy
            result = convert_legacy(args.legacy_root, args.output)
        elif args.command == "generate":
            # One preparation command for all generated runtime artifacts.
            import subprocess
            check(args.workspace)
            generate(args.workspace, write=True)
            for script, action in (("scripts/compose_geometry.py", "--write"),
                                   ("scripts/compose_localization.py", "--write"),
                                   ("src/sisyphus_nav/scripts/compose_nav2_params.py", "--write"),
                                   ("scripts/config_contracts.py", "--write-mapping")):
                completed = subprocess.run([sys.executable, "-B", str(args.workspace / script), action],
                                           capture_output=True, text=True, timeout=60)
                if completed.returncode:
                    raise ValueError(completed.stderr or completed.stdout)
            result = check(args.workspace)
        elif args.command == "check":
            result = (check_explicit(active_source, compiler_prefix) if active_source else
                      check(args.workspace, args.installed, args.install_base))
        else:
            prefix = args.install_base or args.workspace / "install"
            root = (active_source.path.parent if active_source else
                    prefix / "sentry_config/share/sentry_config/config" if args.installed else args.workspace / "config")
            repository = active_source.repository if active_source else ConfigRepository(root)
            config = repository.resolve(args.profile, _overrides(args.set))
            if args.command == "show":
                result = config.report()
                if args.group:
                    result["values"] = {key: value for key, value in result["values"].items()
                                        if key.startswith(args.group + ".")}
                    result["sources"] = {key: result["sources"][key] for key in result["values"]}
                    result["documentation"] = {key: result["documentation"][key] for key in result["values"]}
            elif args.command == "explain":
                result = dict(profile=args.profile, config_root=str(root),
                              parameter=config.explain(args.key), boundary=BOUNDARY,
                              origin="explicit_file" if active_source else "installed" if args.installed else "source")
            else:
                result = dict(baseline=args.against, profile=args.profile, config_root=str(root),
                              changes=diff(repository.resolve(args.against), config), boundary=BOUNDARY)
            if getattr(args, "robot_radius", None) is not None:
                if active_source:
                    from ament_index_python.packages import get_package_share_directory
                    nav_file = Path(get_package_share_directory("sisyphus_nav")) / "config/nav2_params_terrain_static.yaml"
                    nav_raw = active_source.snapshot.read("factory/radius_nav2", nav_file).decode()
                else:
                    nav_file = args.nav2_file or ((prefix / "sisyphus_nav/share/sisyphus_nav" if args.installed
                                                  else args.workspace / "src/sisyphus_nav") /
                                                 "config/nav2_params_terrain_static.yaml")
                    nav_raw = nav_file.read_text()
                _, trace = radius_rewrites(load_yaml(nav_raw), args.robot_radius, config)
                result["radius_derivation"] = dict(nav2_file=str(nav_file), costmaps=trace,
                                                   boundary="Explicit radius rewrite only; no live graph/footprint observation.")
        if active_source:
            active_source.snapshot.verify()
            result["configuration"] = active_source.report("installed")
        if format_name == "json":
            print(json.dumps(result, indent=2, ensure_ascii=False, allow_nan=False))
        elif args.command == "explain":
            explain_text(result)
        elif args.command == "convert":
            print(f"Converted (offline only): {result['output']} | profiles: {', '.join(result['profiles'])}")
        elif args.command in ("check", "generate"):
            for row in result["checks"]:
                print(("OK " if row["passed"] else "FAIL ") + row["name"])
            for path in result["inactive_legacy_artifacts"]:
                print("INACTIVE legacy artifact (not read): " + path)
            if active_source:
                print("活动数据（安装态解析器）: " + str(active_source.path))
                print("工厂数值差异单列，不要求活动数据相等；完整入口策略请查询 plan。")
        elif args.command == "show":
            print(f"{args.profile} | {result['config_root']}\n{BOUNDARY}\n")
            if active_source:
                print("显式活动数据: " + str(active_source.path))
            for key, value in result["values"].items():
                source = result["sources"][key][-1]
                print(f"{key} = {value!r} [{SPECS[key].unit}] <- {source['file']}#{source['key']}")
            if "radius_derivation" in result:
                print(json.dumps(result["radius_derivation"], indent=2, ensure_ascii=False))
        else:
            print(f"{args.against} -> {args.profile} | {result['config_root']}")
            for row in result["changes"]:
                label = "value" if row["value_changed"] else "source only"
                print(f"{row['key']}: {row['before']!r} -> {row['after']!r} ({label})")
            print(BOUNDARY)
        return 0 if result.get("passed", True) else 1
    except (OSError, ValueError, RuntimeError, KeyError, TypeError, yaml.YAMLError) as error:
        print("Configuration error: " + str(error), file=sys.stderr)
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
