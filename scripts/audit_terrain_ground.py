#!/usr/bin/env python3
"""Locate strict ground-support failures in saved, actual LOAM fine inputs.

Reconstructs the current-frame local grid for diagnosis and checks its counts
against the real node. It does not relabel unsupported cells as free space.
"""
import argparse
import json
from pathlib import Path
import numpy as np
import yaml


def cells(xyz, pose):
    # Match the existing C++ grid's truncation/negative-side adjustment.
    shifted = xyz[:, :2] - np.asarray(pose[:2], dtype=np.float32) + np.float32(.1)
    index = np.trunc(shifted / np.float32(.2)).astype(np.int64) + 25
    index -= (shifted < 0).astype(np.int64)
    return index


def diagnose(points, row, params):
    xyz = np.column_stack([points[k] for k in ('x','y','z')]).astype(np.float32)
    pose = np.asarray(row['lidar_pose'], dtype=np.float32)
    leaf = np.float32(params['scanVoxelSize'])
    # Incremental float32 means, in the original serialized point order.
    aggregates = {}
    for point, key in zip(xyz, np.floor(xyz/leaf).astype(np.int64)):
        key = tuple(key)
        if key not in aggregates:
            aggregates[key] = [point.copy(),1]
        else:
            mean, count = aggregates[key]
            aggregates[key] = [(mean*np.float32(count)+point)/np.float32(count+1),count+1]
    geometry = np.array([v[0] for v in aggregates.values()],dtype=np.float32)
    ref = params.get('ground_reference_z',0.)
    band = params.get('ground_support_band',.04)
    support_min = params['minBlockPointNum']
    zlo,zhi = params['minRelZ'],params['maxRelZ']
    valid_ground = ((geometry[:,2]-pose[2] > zlo) & (geometry[:,2]-pose[2] < zhi) &
                    (np.abs(geometry[:,2]-ref) <= band))
    ground_cells = cells(geometry[valid_ground],pose)
    support = np.zeros((51,51),dtype=np.int64)
    for dx in (-1,0,1):
        for dy in (-1,0,1):
            positions = ground_cells + np.array([dx,dy])
            valid = ((positions>=0)&(positions<51)).all(axis=1)
            positions = positions[valid]
            np.add.at(support,(positions[:,0],positions[:,1]),1)
    raw_cells = cells(xyz,pose)
    radius = np.linalg.norm(xyz[:,:2]-pose[:2],axis=1)
    candidates = ((xyz[:,2]-pose[2] > zlo) & (xyz[:,2]-pose[2] < zhi) &
                  (radius <= params['ground_required_radius']) &
                  ((raw_cells>=0)&(raw_cells<51)).all(axis=1))
    raw_indices = np.flatnonzero(candidates)
    locations = raw_cells[candidates]
    unsupported = np.zeros(len(xyz),bool)
    unsupported[raw_indices] = support[locations[:,0],locations[:,1]] < support_min
    unique = np.unique(locations,axis=0)
    valid_cells = int((support[unique[:,0],unique[:,1]] >= support_min).sum())
    actual = row['terrain_map']
    reconstruction = {'cells':len(unique),'valid_cells':valid_cells,'unexplained':int(unsupported.sum())}
    exact = all(reconstruction[k] == actual[k] for k in reconstruction)
    groups = []
    for low,high in ((0.,.65),(.65,1.),(1.,2.5),(2.5,5.)):
        select = unsupported & (radius>low) & (radius<=high)
        groups.append({'radius_m':[low,high],'unexplained_points':int(select.sum()),
                       'z_quantiles':np.quantile(xyz[select,2],[0.,.5,1.]).tolist() if select.any() else [],
                       'within_nominal_vehicle_height':int((select & (xyz[:,2]>=ref) & (xyz[:,2]<=ref+params['vehicleHeight'])).sum())})
    bad_cells = unique[support[unique[:,0],unique[:,1]] < support_min]
    return {'stamp':row['stamp'],'relative_s':row['relative_s'],
            'node_counts':{k:actual[k] for k in reconstruction},'reconstructed_counts':reconstruction,
            'counts_match_real_node':exact,'by_radius':groups},support,bad_cells


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('experiment',type=Path)
    args=parser.parse_args()
    target=args.experiment/'ground_audit'
    target.mkdir(exist_ok=False)
    params=yaml.safe_load((args.experiment/'terrain_analysis.yaml').read_text())['/**']['ros__parameters']
    rows=json.loads((args.experiment/'records.json').read_text())
    reports=[]
    plot=None
    for path in sorted(args.experiment.glob('input_*_registered_scan_obstacles.npz')):
        index=int(path.name.split('_')[1])
        points=np.load(path)['points']
        report,support,bad=diagnose(points,rows[index],params)
        reports.append(report)
        if plot is None: plot=(support,bad,report)
    if not reports: raise RuntimeError('comparison has no saved fine inputs')
    summary={'frames':reports,'all_counts_match_real_node':all(r['counts_match_real_node'] for r in reports),
             'limits':['Grid reconstruction is diagnostic; the real node status remains authoritative.',
                       'Height relative to the configured nominal plane is not a true obstacle label.',
                       'No thresholds, required radii or unavailable-cell semantics were relaxed.']}
    (target/'summary.json').write_text(json.dumps(summary,indent=2))
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    support,bad,report=plot
    fig,ax=plt.subplots(figsize=(7,6),layout='constrained')
    image=ax.imshow(support.T,origin='lower',extent=[-5.1,5.1,-5.1,5.1],vmin=0,vmax=params['minBlockPointNum'],cmap='viridis')
    ax.scatter((bad[:,0]-25)*.2,(bad[:,1]-25)*.2,marker='x',c='red',s=25,label='Observed cell with insufficient ground')
    for radius in (.65,2.5,5.): ax.add_patch(plt.Circle((0,0),radius,fill=False,ls='--',color='white',lw=.8))
    ax.set(xlabel='x relative to LiDAR odometry (m)',ylabel='y relative to LiDAR odometry (m)',
           title=f"Ground support, t={report['relative_s']:.2f}s; red cells remain unavailable")
    ax.legend(loc='upper right',fontsize=8)
    fig.colorbar(image,ax=ax,label='Independent spatial ground samples (clipped)')
    fig.savefig(target/'ground_support.png',dpi=180)
    plt.close(fig)
    print(json.dumps(summary,indent=2))


if __name__ == '__main__': main()
