#!/usr/bin/env python3
"""Analyze a stopped navigation recording without ROS playback or source writes."""

import argparse
import json
import math
import os
from pathlib import Path
import sys

from evidence.navigation import read_run, summarize
from evidence.navigation_report import markdown, render


def positive(text):
    value = float(text)
    if not math.isfinite(value) or value <= 0:
        raise argparse.ArgumentTypeError('Must be finite and positive')
    return value


def window(text):
    try:
        start, end = [float(value) for value in text.split(':')]
        if not math.isfinite(start) or not math.isfinite(end) or start < 0 or end <= start:
            raise ValueError()
        return start, end
    except ValueError:
        raise argparse.ArgumentTypeError('Window must be START:END with 0 <= START < END') from None


def safe_json(value):
    if isinstance(value, float) and not math.isfinite(value):
        return None
    if isinstance(value, dict):
        return {key: safe_json(item) for key, item in value.items()}
    if isinstance(value, (list, tuple)):
        return [safe_json(item) for item in value]
    return value


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('run', type=Path)
    parser.add_argument('--output', type=Path, required=True, help='New directory outside the source experiment')
    parser.add_argument('--window', type=window, action='append', help='Repeat START:END in seconds; default controller log intervals')
    parser.add_argument('--max-pose-gap', type=positive, default=.3)
    parser.add_argument('--max-map-age', type=positive, default=3.)
    parser.add_argument('--max-tf-age', type=positive, default=.5)
    parser.add_argument('--causal-maps', action='store_true', help='Use only maps stamped before each path sample')
    parser.add_argument('--no-plots', action='store_true')
    args = parser.parse_args()
    output = args.output.expanduser().absolute()
    if output.exists() or output.is_symlink() or output.resolve().is_relative_to(args.run.resolve()):
        parser.error('--output must be a new directory outside the source experiment')
    output.mkdir(parents=True)
    os.environ.setdefault('MPLCONFIGDIR', str(output / '.matplotlib'))
    try:
        data = read_run(args.run)
        report = summarize(data, args.window, max_pose_gap=args.max_pose_gap,
                           max_map_age=args.max_map_age, max_tf_age=args.max_tf_age, causal_maps=args.causal_maps)
        artifacts = [] if args.no_plots else render(report, data, output)
        report['artifacts'] = artifacts
        (output / 'analysis.json').write_text(json.dumps(safe_json(report), ensure_ascii=False, indent=2, allow_nan=False) + '\n')
        (output / 'report.md').write_text(markdown(report, artifacts))
        print(json.dumps({'analysis_completed': report['analysis_completed'], 'controller_intervals': len(report['controller_intervals']),
                          'actions': len(report['actions']), 'warnings': report['warnings'],
                          'source_hashes_unchanged': report['source_hashes_unchanged'], 'output': str(output)}, ensure_ascii=False, indent=2))
        return 0 if report['analysis_completed'] else 1
    except (OSError, ValueError, RuntimeError, ImportError) as error:
        (output / 'error.json').write_text(json.dumps({'analysis_completed': False, 'error': str(error)}, ensure_ascii=False, indent=2) + '\n')
        print(str(error), file=sys.stderr)
        return 1


if __name__ == '__main__':
    raise SystemExit(main())
