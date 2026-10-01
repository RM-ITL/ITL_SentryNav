#!/usr/bin/env python3
"""Check, copy or fetch a stopped experiment; always retain source data."""

import argparse
import json
import math
from pathlib import Path
import signal
import subprocess
import sys

from evidence.report import assess
from evidence.transfer import Source, transfer, write_json


def positive_seconds(text):
    value = float(text)
    if not math.isfinite(value) or value <= 0:
        raise argparse.ArgumentTypeError('Timeout must be finite and positive')
    return value


def parser():
    result = argparse.ArgumentParser(description=__doc__)
    commands = result.add_subparsers(dest='command', required=True)
    check = commands.add_parser('check', help='Read-only layered assessment of current files')
    check.add_argument('source', type=Path)
    check.add_argument('--output', type=Path, help='New report outside the experiment directory')
    for name in ('archive', 'fetch'):
        command = commands.add_parser(name, help='Copy into a dedicated resumable archive; preserve source')
        if name == 'fetch':
            command.add_argument('host', help='Explicit [user@]host; this command connects over SSH')
            command.add_argument('--port', type=int, default=22)
        command.add_argument('source', help='Experiment directory (fetch accepts remote ~/ paths)')
        command.add_argument('destination', type=Path, help='Dedicated archive containing data/ and reports')
        command.add_argument('--timeout', type=positive_seconds, default=1800)
    for command in (check, *[commands.choices[n] for n in ('archive', 'fetch')]):
        command.add_argument('--mode', choices=('raw', 'mapping', 'navigation'), help='Defaults to recorded mode')
    return result


def summary(report):
    return {key: report[key] for key in ('root', 'mode', 'passed', 'content_complete', 'raw_usable', 'mode_usable', 'layers')}


def main():
    args = parser().parse_args()
    try:
        if args.command == 'check':
            if args.output and (args.output.resolve().is_relative_to(args.source.resolve()) or
                                args.output.exists() or args.output.is_symlink()):
                raise ValueError('Report output must be a new path outside the experiment')
            report = assess(args.source, args.mode)
            if args.output:
                write_json(args.output, report)
            print(json.dumps(summary(report), ensure_ascii=False, indent=2))
            return 0 if report['passed'] else 1
        source = Source(args.source, host=getattr(args, 'host', None),
                        port=getattr(args, 'port', 22), timeout=args.timeout)
        ledger, report = transfer(source, args.destination, mode=args.mode)
        print(json.dumps({'transfer': ledger, 'assessment': summary(report)}, ensure_ascii=False, indent=2))
        return 0 if report['passed'] else 1
    except (OSError, ValueError, RuntimeError, subprocess.TimeoutExpired) as error:
        print('Evidence operation failed: ' + str(error), file=sys.stderr)
        return 2


if __name__ == '__main__':
    def interrupted(signum, _frame):
        raise InterruptedError('Interrupted by signal ' + str(signum))
    for sig in (signal.SIGTERM, signal.SIGHUP):
        signal.signal(sig, interrupted)
    try:
        raise SystemExit(main())
    except KeyboardInterrupt:
        raise SystemExit(130)
