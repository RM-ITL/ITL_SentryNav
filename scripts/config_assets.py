#!/usr/bin/env python3
"""Inventory/check root configuration ownership, or print CMake installation data."""
import argparse
import json
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'src/sentry_config'))
from sentry_config.layout import load_layout, COMPONENT_FILES  # noqa: E402


def inventory(root):
    root = Path(root)
    config = root / 'config'
    layout = load_layout(config)
    result = []
    for target, relative in layout['assets'].items():
        source = config / relative
        old = root / 'src' / target
        result.append(dict(source='config/' + relative, destination=target,
                           exists=source.is_file(), duplicate_source=old.exists()))
    for relative in sorted({p for rows in layout['nav2_fragments'].values() for p in rows}):
        result.append(dict(source='config/' + relative, destination='generated Nav2 profiles',
                           exists=(config / relative).is_file(), duplicate_source=False))
    for relative in COMPONENT_FILES.values():
        result.append(dict(source='config/' + relative, destination='sentry_config component binding',
                           exists=(config / relative).is_file(), duplicate_source=False))
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--workspace', type=Path, default=ROOT)
    parser.add_argument('--package', help='emit source|package-relative install destination for CMake')
    parser.add_argument('--check', action='store_true')
    args = parser.parse_args()
    try:
        layout = load_layout(args.workspace / 'config')
        if args.package:
            for destination, source in layout['assets'].items():
                package, relative = destination.split('/', 1)
                if package == args.package:
                    path = args.workspace / 'config' / source
                    if not path.is_file():
                        raise ValueError('Missing maintained configuration: ' + str(path))
                    print('config/' + source + '|' + relative)
            return 0
        result = inventory(args.workspace)
        passed = all(row['exists'] and not row['duplicate_source'] for row in result)
        print(json.dumps(dict(passed=passed, files=result,
                              boundary='Maintenance ownership only; not runtime/safety validation.'),
                         ensure_ascii=False, indent=2))
        return 0 if passed or not args.check else 1
    except (OSError, ValueError) as error:
        print(str(error), file=sys.stderr)
        return 1


if __name__ == '__main__':
    raise SystemExit(main())
