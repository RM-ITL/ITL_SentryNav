#!/usr/bin/env python3
"""Generate/check complete native Point-LIO simulation YAML from root configuration."""
import argparse
import json
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'src/sentry_config'))
from sentry_config.localizationgen import check  # noqa: E402


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    action = parser.add_mutually_exclusive_group(required=True)
    action.add_argument('--write', action='store_true')
    action.add_argument('--check', action='store_true')
    parser.add_argument('--workspace', type=Path, default=ROOT)
    args = parser.parse_args()
    try:
        errors = check(args.workspace, args.write)
        print(json.dumps({'passed': not errors, 'stale_outputs': errors}))
        return int(bool(errors))
    except (OSError, ValueError, KeyError, TypeError) as error:
        print('Localization configuration error: ' + str(error), file=sys.stderr)
        return 1


if __name__ == '__main__':
    raise SystemExit(main())
