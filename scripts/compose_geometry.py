#!/usr/bin/env python3
"""Generate nominal geometry using the same pure implementation as runtime prepare."""
import argparse
import json
from pathlib import Path
import sys

WORKSPACE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(WORKSPACE / 'src/sentry_config'))
from sentry_config.geometry import (check, render, render_bytes, render_snapshot, load_bytes,
                                    values, vector, rotation, numbers, PROFILE, FRAGMENT,
                                    TEMPLATE, URDF_TEMPLATE, URDF_OUTPUT, VARIANTS)


def load(workspace):
    return load_bytes((Path(workspace) / 'config/robot/geometry.yaml').read_bytes())


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    action = parser.add_mutually_exclusive_group(required=True)
    action.add_argument('--check', action='store_true')
    action.add_argument('--write', action='store_true')
    parser.add_argument('--workspace', type=Path, default=WORKSPACE)
    args = parser.parse_args()
    errors = check(args.workspace, args.write)
    print(json.dumps({'passed': not errors, 'stale_outputs': errors,
                      'boundary': 'Nominal geometry consistency; not mechanical calibration.'}))
    return int(bool(errors))


if __name__ == '__main__':
    raise SystemExit(main())
