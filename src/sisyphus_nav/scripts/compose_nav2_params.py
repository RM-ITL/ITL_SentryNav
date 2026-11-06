#!/usr/bin/env python3
"""Compose Nav2 profiles at development time; ROS still loads ordinary installed YAML.

P3b: the single implementation lives in sentry_config.nav2gen (pure snapshot
functions). This development wrapper keeps the historical CLI and helper names
as thin delegating shims; it does not maintain a second merge/compose path.
Maps merge recursively; lists/scalars replace. No launch substitutions are
executed here. --check compares typed values, allowing comments in outputs.
"""
import argparse
import json
from pathlib import Path
import sys

import yaml

PACKAGE = Path(__file__).resolve().parents[1]
SOURCE_ROOT = PACKAGE.parent / "sentry_config"
if (SOURCE_ROOT / "sentry_config" / "nav2gen.py").is_file():
    sys.path.insert(0, str(SOURCE_ROOT))

from sentry_config import nav2gen
from sentry_config.core import load_yaml, typed_equal
from sentry_config.plan import InputSnapshot, sha256

PROFILES = nav2gen.PROFILES
OUTPUTS = nav2gen.OUTPUTS
BOUNDARY = "Profile only; launch and CLI overrides are not applied."


def source_directory():
    """Development sources first; installed factory snapshot as the fallback."""
    root = PACKAGE.parent.parent / "config"
    if (root / "resources.yaml").is_file():
        return root
    snapshot = PACKAGE / "factory_sources"
    if (snapshot / "manifest.json").is_file():
        return snapshot
    raise ValueError("No Nav2 fragment sources (config_sources/factory_sources)")


def generator_identity():
    directory = Path(nav2gen.__file__).parent
    return nav2gen.compose_identity([Path(__file__).read_bytes(),
                                     Path(nav2gen.__file__).read_bytes(),
                                     (directory / 'core.py').read_bytes(),
                                     (directory / 'layout.py').read_bytes()])


def sources_map():
    return {fragment: nav2gen.source_identifier(fragment) for fragment in nav2gen.FRAGMENTS}


def compose(profile, directory=None):
    """Legacy helper: returns (parameters, provenance) from one source directory."""
    snapshot = InputSnapshot()
    nav2gen.freeze_fragments(snapshot, directory or source_directory())
    composition = nav2gen.compose(snapshot, profile, sources=sources_map(),
                                  identity=generator_identity())
    return composition.parameters, composition.provenance


def read(path):
    """Legacy helper: strict mapping load."""
    value = load_yaml(Path(path).read_text())
    return value


def merge(target, overlay, provenance, source, prefix=''):
    """Legacy helper delegating to the single merge implementation."""
    return nav2gen.merge(target, overlay, provenance, source, prefix)


def write_sidecars(destination, snapshot, finals):
    destination.mkdir(parents=True, exist_ok=True)
    for profile in PROFILES:
        composition = nav2gen.compose(snapshot, profile, sources=sources_map(),
                                      identity=generator_identity())
        document = dict(schema_version=1, profile=profile, sources=composition.sources,
                        histories=composition.histories,
                        generator_sha256=composition.identity,
                        output_sha256=sha256(finals[profile]))
        path = destination / (OUTPUTS[profile] + '.json')
        path.write_text(json.dumps(document, sort_keys=True, indent=2) + '\n')


def write_snapshot(destination, snapshot):
    """Freeze the factory fragment bytes plus a manifest for independent installs."""
    destination.mkdir(parents=True, exist_ok=True)
    fragments = {}
    for fragment in nav2gen.FRAGMENTS:
        raw = snapshot.payload(nav2gen.source_identifier(fragment))
        name = fragment + '.yaml'
        fragments[name] = sha256(raw)
        (destination / name).write_bytes(raw)
    physical = {}
    for identifier in snapshot.report():
        if identifier == nav2gen.SOURCE_PREFIX + '_layout/resources.yaml':
            relative = 'resources.yaml'
        elif identifier.startswith(nav2gen.SOURCE_PREFIX + '_source/'):
            relative = identifier.split('_source/', 1)[1]
        else:
            continue
        raw = snapshot.payload(identifier)
        path = destination / relative
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_bytes(raw)
        physical[relative] = sha256(raw)
    document = dict(schema_version=2 if physical else 1, fragments=fragments,
                    generator_identity=generator_identity())
    if physical:
        document['source_files'] = physical
    (destination / 'manifest.json').write_text(json.dumps(document, sort_keys=True, indent=2) + '\n')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    action = parser.add_mutually_exclusive_group(required=True)
    action.add_argument('--check', action='store_true', help='read-only check all committed profiles')
    action.add_argument('--write', action='store_true', help='regenerate changed profiles in config/')
    action.add_argument('--profile', choices=PROFILES, help='print one expanded profile')
    parser.add_argument('--provenance', action='store_true', help='with --profile, print source per leaf as JSON')
    parser.add_argument('--sidecar-dir', type=Path, help='write hash-bound provenance after successful check')
    parser.add_argument('--snapshot-dir', type=Path, help='write the factory fragment snapshot after successful check')
    args = parser.parse_args()
    if args.provenance and not args.profile:
        parser.error('--provenance requires --profile')
    try:
        directory = source_directory()
        snapshot = InputSnapshot()
        nav2gen.freeze_fragments(snapshot, directory)
        if args.profile:
            composition = nav2gen.compose(snapshot, args.profile, sources=sources_map(),
                                          identity=generator_identity())
            print(json.dumps({'profile': args.profile, 'parameters': composition.parameters,
                              'sources': composition.provenance, 'boundary': BOUNDARY},
                             ensure_ascii=False, indent=2) if args.provenance else
                  yaml.safe_dump(composition.parameters, sort_keys=False, allow_unicode=True), end='\n')
            return 0
        if args.write and directory != PACKAGE.parent.parent / 'config':
            parser.error('--write requires the development functional config tree')
        errors, finals = [], {}
        for profile in PROFILES:
            composition = nav2gen.compose(snapshot, profile, sources=sources_map(),
                                          identity=generator_identity())
            path = PACKAGE / 'config' / OUTPUTS[profile]
            if path.is_file():
                raw = snapshot.read("nav2_output/" + path.name, path)
                if typed_equal(load_yaml(raw.decode()), composition.parameters):
                    finals[profile] = raw
                    print(f'OK {OUTPUTS[profile]}')
                    continue
            if args.write:
                temporary = path.with_suffix('.yaml.tmp')
                temporary.write_bytes(composition.output)
                temporary.replace(path)
                finals[profile] = composition.output
                print(f'WROTE {OUTPUTS[profile]}')
            else:
                errors.append(OUTPUTS[profile])
        if errors:
            print('Profiles differ from sources: ' + ', '.join(errors), file=sys.stderr)
            return 1
        if args.sidecar_dir:
            write_sidecars(args.sidecar_dir, snapshot, finals)
        if args.snapshot_dir:
            write_snapshot(args.snapshot_dir, snapshot)
        return 0
    except (OSError, ValueError, yaml.YAMLError) as error:
        print(str(error), file=sys.stderr)
        return 1


if __name__ == '__main__':
    raise SystemExit(main())
