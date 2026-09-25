#!/usr/bin/env python3
"""Plan C1/C2/C3 source audit using the actual C++ ObstacleSupport algorithm.

Inputs are real terrain node's classified diagnostic points. Unavailable ground
regions remain unavailable: these algorithm-only results never count as Nav2
success, and omitted voxel members are mapped to their selected representative.
"""
import argparse
import collections
import hashlib
import json
from pathlib import Path
import subprocess

import numpy as np
import yaml

ROOT = Path(__file__).resolve().parents[1]


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def times(points, prefix):
    return points[prefix + '_sec'].astype(np.int64) * 10**9 + points[prefix + '_nsec']


def key(xyz, height):
    return tuple(np.floor(np.asarray(xyz, dtype=np.float64) / .05).astype(int)) + (height >= .05,)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--comparison', type=Path, required=True)
    parser.add_argument('--reference', type=Path, help='optional audit_labeled_scene summary.json')
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--probe', type=Path, default=ROOT/'build/terrain_analysis/obstacle_support_probe')
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=False)
    rows = json.loads((args.comparison/'records.json').read_text())
    reference = json.loads(args.reference.read_text()) if args.reference else {'cells': []}
    params = yaml.safe_load((args.comparison/'terrain_analysis.yaml').read_text())['/**']['ros__parameters']
    # The probe intentionally freezes current defaults, not a separately tuned profile.
    overrides = [p for p in params if p.startswith(('obstacle_support_', 'obstacle_association_',
                 'obstacle_clearance_', 'obstacle_weak_')) and p != 'obstacle_support_mode']
    if overrides or params['scanVoxelSize'] != .05:
        raise RuntimeError('probe only supports the frozen default C profile: ' + str(overrides))
    inputs = {}
    payload = []
    input_hashes = {}
    for index, row in enumerate(rows):
        path = args.comparison/f'diagnostic_{index:04d}_terrain_obstacles_shadow.npz'
        if not path.exists():
            payload.append(f"{row['stamp']} 0 0 0 0\n")
            continue
        input_hashes[path.name] = digest(path)
        points = np.load(path)['points']
        frames = times(points, 'frame')
        if not len(frames):
            payload.append(f"{row['stamp']} 0 0 0 0\n")
            continue
        if len(np.unique(frames)) != 1:
            raise RuntimeError('probe requires a single source frame')
        measured, expiry, intervals = (times(points, p) for p in ('m', 't', 'interval'))
        source_frame = int(frames[0])
        inputs[row['stamp']] = (index, points)
        payload.append(f"{row['stamp']} {source_frame} {row['lidar_pose'][0]:.17g} {row['lidar_pose'][1]:.17g} {len(points)}\n")
        for i, point in enumerate(points):
            payload.append(' '.join([*(format(float(point[k]), '.9g') for k in ('x','y','z','intensity')),
                                   str(int(expiry[i])),str(int(measured[i])),str(int(frames[i])),
                                   str(int(point['point_index'])),str(int(point['source_generation'])),
                                   str(int(intervals[i]))]) + '\n')
    data = ''.join(payload)
    (args.output/'probe_input.txt').write_text(data)
    del data, payload
    modes = {}
    for mode in ('representative', 'spatial', 'temporal'):
        with (args.output/'probe_input.txt').open() as stream:
            result = subprocess.run([str(args.probe.resolve()), mode], stdin=stream, text=True, capture_output=True)
        (args.output/f'{mode}.txt').write_text(result.stdout)
        (args.output/f'{mode}.stderr').write_text(result.stderr)
        if result.returncode:
            raise RuntimeError(f'{mode} probe failed: {result.returncode}')
        reports = {}
        for line in result.stdout.splitlines():
            values = line.split()
            if values[0] == 'F':
                stamp = int(values[1])
                current = {'stamp':stamp, 'subset_available':bool(int(values[2])),
                           'input_points':int(values[3]), 'output_points':int(values[4]),
                           'decision_count':int(values[5]), 'reason':values[6], 'decisions':[]}
                reports[stamp] = current
            elif values[0] == 'D':
                current['decisions'].append({'source_frame':int(values[1]), 'point_index':int(values[2]),
                    'xyz':[float(v) for v in values[3:6]], 'height':float(values[6]),
                    'expiry_ns':int(values[7]), 'state':int(values[8]),
                    'neighbours':int(values[9]), 'frames':int(values[10])})
            else:
                raise RuntimeError('unexpected native probe output')
        assert len(reports) == len(rows)
        assert all(r['decision_count'] == len(r['decisions']) for r in reports.values())
        labeled = []
        for cell in reference['cells']:
            for source in cell['source_returns']:
                identity = (source['frame_ns'], source['point_index'])
                found = []
                for stamp, (index, points) in inputs.items():
                    matches = (times(points,'frame') == identity[0]) & (points['point_index'] == identity[1])
                    for point in points[matches]:
                        group = key([point[k] for k in ('x','y','z')], float(point['intensity']))
                        decisions = [d for d in reports[stamp]['decisions'] if key(d['xyz'],d['height']) == group]
                        assert len(decisions) <= 1
                        found.append({'stamp':stamp, 'classified_height':float(point['intensity']),
                            'production_terrain_valid':rows[index]['terrain_map']['valid'],
                            'representative':decisions[0] if decisions else None})
                labeled.append({'cell':cell['cell_id'], 'source_frame':identity[0], 'point_index':identity[1],
                                'strict_tag_admitted':source['strict_tag_admitted'], 'observations':found})
        hist = collections.Counter(d['state'] for r in reports.values() for d in r['decisions'])
        radial = []
        for low, high in ((0., .3), (.3, .65), (.65, 1.), (1., 2.), (2., 5.)):
            counts, cells_per_frame = [], []
            for row in rows:
                report = reports[row['stamp']]
                if not report['subset_available']:
                    continue  # Report missing frames separately; never count them as zero obstacles.
                xy = np.asarray([d['xyz'][:2] for d in report['decisions'] if d['state'] in (1, 2, 3)],
                                dtype=np.float64).reshape(-1, 2)
                radius = np.linalg.norm(xy - np.asarray(row['robot']), axis=1)
                selected = xy[(radius >= low) & (radius < high)]
                counts.append(len(selected))
                cells_per_frame.append(len(np.unique(np.floor(selected/.05).astype(np.int64), axis=0)))
            radial.append({'radius_m':[low,high], 'available_subset_frames':len(counts),
                           'obstacle_representatives_total':sum(counts),
                           'obstacle_5cm_cells_median':float(np.median(cells_per_frame)) if counts else None,
                           'frames_with_obstacle':sum(n>0 for n in counts)})
        modes[mode] = {'frames':len(reports), 'subset_available_frames':sum(r['subset_available'] for r in reports.values()),
                       'reasons':dict(collections.Counter(r['reason'] for r in reports.values())),
                       'decision_states':dict(hist), 'by_radius':radial, 'labeled_sources':labeled}
        (args.output/f'{mode}_frames.json').write_text(json.dumps(list(reports.values()),indent=2))
    summary = {'modes':modes,
        'production_valid_frames':sum(row['terrain_map']['valid'] for row in rows),
        'nav2_effect_acceptance_pass':False,
        'state_meanings':{'1':'representative or spatially supported', '2':'temporally supported',
                          '3':'weak, immediately retained', '4':'expired with clearance evidence',
                          '5':'old geometry not re-emitted'},
        'classified_input_hashes':input_hashes,
        'hashes':{str(p):digest(p) for p in (args.probe,Path(__file__),args.reference,
            args.comparison/'records.json',ROOT/'src/terrain_analysis/include/terrain_analysis/obstacle_support.hpp') if p},
        'limits':['Classified subset is from actual terrain_obstacles_shadow; unsupported regions are absent and remain unavailable.',
                  'Production support is bypassed while ground is invalid. This probe runs it separately for the plan C audit.',
                  'Algorithm default profile only. No thresholds were tuned and no output was used by a consumer.',
                  'Radial counts include real and false obstacles; missing source/subset frames are not zero occupancy.',
                  'Missing/empty classified diagnostics reset the probe and are reported unavailable.',
                  'Source removal from a voxel is not obstacle removal when another representative remains.',
                  'Historical false-cell labels do not label every member of a mixed voxel as false.']}
    (args.output/'summary.json').write_text(json.dumps(summary,indent=2))
    for mode, report in modes.items():
        print(mode, 'subset available',report['subset_available_frames'], 'decisions',report['decision_states'])
        for source in report['labeled_sources']:
            if source['cell'] in (8,9): print(' cell',source['cell'],'observations',source['observations'])


if __name__ == '__main__':
    main()
