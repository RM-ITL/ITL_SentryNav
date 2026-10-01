#!/usr/bin/env python3
"""Compose Nav2 profiles at development time; ROS still loads ordinary installed YAML.

Maps merge recursively; lists/scalars replace. No launch substitutions are
executed here. --check compares typed values, allowing comments in outputs.
"""
import argparse
import copy
import json
from pathlib import Path
import sys

import yaml

PACKAGE = Path(__file__).resolve().parents[1]
PROFILES = {
    'terrain_static': ('common', 'terrain', 'terrain_static'),
    'terrain': ('common', 'terrain', 'terrain_rolling'),
    'simulation': ('common', 'terrain', 'simulation'),
    'scan_legacy': ('common', 'scan_legacy'),
}
OUTPUTS = {
    'terrain_static': 'nav2_params_terrain_static.yaml',
    'terrain': 'nav2_params_terrain.yaml',
    'simulation': 'nav2_params_simulation.yaml',
    'scan_legacy': 'nav2_params.yaml',
}


class UniqueLoader(yaml.SafeLoader):
    pass


def unique_mapping(loader, node, deep=False):
    result = {}
    for key_node, value_node in node.value:
        key = loader.construct_object(key_node, deep=deep)
        if not isinstance(key, str) or key in result:
            raise ValueError(f'Parameter keys must be unique strings: {key!r}')
        result[key] = loader.construct_object(value_node, deep=deep)
    return result


UniqueLoader.add_constructor(yaml.resolver.BaseResolver.DEFAULT_MAPPING_TAG, unique_mapping)


def read(path):
    result = yaml.load(path.read_text(), Loader=UniqueLoader)
    if not isinstance(result, dict):
        raise ValueError(f'Expected mapping: {path}')
    return result


def typed_equal(left, right):
    if type(left) is not type(right):
        return False
    if isinstance(left, dict):
        return left.keys() == right.keys() and all(typed_equal(left[k], right[k]) for k in left)
    if isinstance(left, list):
        return len(left) == len(right) and all(typed_equal(x,y) for x,y in zip(left,right))
    return left == right


def merge(target, overlay, provenance, source, prefix=''):
    for key, value in overlay.items():
        path = f'{prefix}.{key}' if prefix else key
        if isinstance(value, dict):
            if key in target and not isinstance(target[key], dict):
                raise ValueError(f'Mapping replaces scalar/list at {path}')
            child = target.setdefault(key, {})
            merge(child, value, provenance, source, path)
        else:
            if isinstance(target.get(key), dict):
                raise ValueError(f'Scalar/list replaces mapping at {path}')
            target[key] = copy.deepcopy(value)
            provenance[path] = source


def compose(profile, source_directory=None):
    directory = Path(source_directory or PACKAGE/'config_sources')
    result, provenance = {}, {}
    for fragment in PROFILES[profile]:
        path = directory/(fragment+'.yaml')
        merge(result, read(path), provenance, path.name)
    for node, value in result.items():
        if not isinstance(value, dict):
            raise ValueError(f'Invalid ROS node section: {node}')
    return result, provenance


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    action = parser.add_mutually_exclusive_group(required=True)
    action.add_argument('--check', action='store_true', help='read-only check all committed profiles')
    action.add_argument('--write', action='store_true', help='regenerate changed profiles in config/')
    action.add_argument('--profile', choices=PROFILES, help='print one expanded profile')
    parser.add_argument('--provenance', action='store_true', help='with --profile, print source per leaf as JSON')
    args = parser.parse_args()
    if args.provenance and not args.profile:
        parser.error('--provenance requires --profile')
    try:
        if args.profile:
            data, provenance = compose(args.profile)
            print(json.dumps({'profile': args.profile, 'parameters': data, 'sources': provenance,
                              'boundary': 'Profile only; launch and CLI overrides are not applied.'},
                             ensure_ascii=False, indent=2) if args.provenance else
                  yaml.safe_dump(data, sort_keys=False, allow_unicode=True), end='\n')
            return 0
        errors = []
        for profile, filename in OUTPUTS.items():
            data, _ = compose(profile)
            path = PACKAGE/'config'/filename
            if path.exists() and typed_equal(read(path), data):
                print(f'OK {filename}')
                continue
            if args.write:
                content = '# Generated from config_sources; edit fragments, then compose_nav2_params.py --write.\n'
                content += yaml.safe_dump(data, sort_keys=False, allow_unicode=True)
                temporary = path.with_suffix('.yaml.tmp')
                temporary.write_text(content)
                temporary.replace(path)
                print(f'WROTE {filename}')
            else:
                errors.append(filename)
        if errors:
            print('Profiles differ from sources: '+', '.join(errors), file=sys.stderr)
            return 1
        return 0
    except (OSError, ValueError, yaml.YAMLError) as error:
        print(str(error), file=sys.stderr)
        return 1


if __name__ == '__main__':
    raise SystemExit(main())
