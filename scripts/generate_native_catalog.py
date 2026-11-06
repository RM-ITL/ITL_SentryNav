#!/usr/bin/env python3
"""Generate type-only metadata from project-owned C++ parameter declarations."""
import argparse
import json
from pathlib import Path
import re

ROOT = Path(__file__).resolve().parents[1]
SOURCES = {
    'point_lio': 'src/point_lio/src/parameters.cpp',
    'terrain_analysis': 'src/terrain_analysis/src/terrainAnalysis.cpp',
    'terrain_analysis_ext': 'src/terrain_analysis_ext/src/terrainAnalysisExt.cpp',
}
OUTPUT = 'src/sentry_config/sentry_config/native_parameter_catalog.json'
TYPES = {'double': 'float', 'float': 'float', 'int': 'int', 'bool': 'bool',
         'string': 'str', 'std::string': 'str', 'std::vector<double>': 'float_array'}


def render(root=ROOT):
    result = {}
    for node, relative in SOURCES.items():
        text = (Path(root) / relative).read_text()
        result[node] = {}
        for kind, name in re.findall(r'declare_parameter<((?:std::vector<\w+>)|[\w:]+)>\s*\(\s*"([^"]+)"', text):
            if kind in TYPES:
                result[node][name] = TYPES[kind]
    return json.dumps(result, indent=2, sort_keys=True) + '\n'


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--write', action='store_true')
    args = parser.parse_args()
    expected = render(); path = ROOT / OUTPUT
    if args.write:
        path.write_text(expected)
    elif not path.is_file() or path.read_text() != expected:
        raise SystemExit('Stale native declaration catalog: run scripts/generate_native_catalog.py --write')
