#!/usr/bin/env python3
"""Check actual partial terrain masks cover every independently reconstructed bad cell."""
import argparse
import json
from pathlib import Path
import numpy as np
import yaml
from audit_terrain_ground import diagnose
from replay_near_cloud import digest


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('comparison',type=Path)
    parser.add_argument('--output',type=Path,required=True)
    args=parser.parse_args()
    args.output.mkdir(parents=True,exist_ok=False)
    rows=json.loads((args.comparison/'records.json').read_text())
    params=yaml.safe_load((args.comparison/'terrain_analysis.yaml').read_text())['/**']['ros__parameters']
    reports=[]
    for path in sorted(args.comparison.glob('input_*_registered_scan_obstacles.npz')):
        index=int(path.name.split('_')[1]);row=rows[index]
        if not row['terrain_map']['partial']: continue
        points=np.load(path)['points']
        report,_,bad=diagnose(points,row,params)
        bounds=np.asarray(row['terrain_map']['unknown_bounds']).reshape(-1,4)
        centres=(bad-25)*.2+np.asarray(row['lidar_pose'][:2])
        uncovered=[]
        for centre in centres:
            lo,hi=centre-.1,centre+.1
            covered=((bounds[:,:2]<=lo+2e-6).all(axis=1)&(bounds[:,2:]>=hi-2e-6).all(axis=1)).any()
            if not covered:uncovered.append(centre.tolist())
        report['uncovered_required_unknown_cells']=uncovered
        report['input_sha256']=digest(path)
        reports.append(report)
    grids=json.loads((args.comparison/'grids.json').read_text())
    usable=[g for g in grids if g['consumer_usable']]
    summary={'saved_frames':reports,
             'all_node_counts_match':bool(reports) and all(r['counts_match_real_node'] for r in reports),
             'all_bad_cells_masked':bool(reports) and all(not r['uncovered_required_unknown_cells'] for r in reports),
             'usable_costmap_snapshots':len(usable),
             'expected_unknown_cell_samples':sum(g['expected_unknown_cells'] for g in usable),
             'unblocked_unknown_cell_samples':sum(g['unknown_cells_not_blocked'] for g in usable),
             'comparison_summary_sha256':digest(args.comparison/'summary.json'),
             'script_sha256':digest(Path(__file__)),
             'limits':['Unexplained observed cells only; not a claim of complete free-space coverage.',
                       'Masks enable a diagnostic partial costmap; navigation/map gates still require full valid ground.']}
    summary['mask_contract_pass']=summary['all_node_counts_match'] and summary['all_bad_cells_masked'] and bool(usable) and not summary['unblocked_unknown_cell_samples']
    (args.output/'summary.json').write_text(json.dumps(summary,indent=2))
    print(json.dumps({k:v for k,v in summary.items() if k!='saved_frames'},indent=2))
    if not summary['mask_contract_pass']:raise SystemExit(1)


if __name__=='__main__':main()
