#!/usr/bin/env python3
"""Measure line-of-sight contradictions for near returns, using recorded per-point rays.

This is an offline hypothesis audit. Rays passing near a point cannot by
themselves exclude a thinner real object; synthetic occlusion tests and a bound
on registration error are required before any consumer may use this evidence.
"""
import argparse
import collections
import json
from pathlib import Path
import sqlite3

import numpy as np
from scipy.spatial import cKDTree

from replay_near_cloud import cloud_array, digest, ns


def stamp_array(points, prefix):
    return points[prefix+'_sec'].astype(np.int64)*10**9+points[prefix+'_nsec']


def xyz_array(points, names=('x','y','z')):
    return np.column_stack([points[n] for n in names]).astype(np.float64)


def fit_world_floor(xyz, origins):
    relative = xyz-origins
    radius = np.linalg.norm(relative[:,:2],axis=1)
    selected = (radius>.65)&(radius<1.7)&(relative[:,2]>-.7)&(relative[:,2]<-.4)
    design = np.column_stack((xyz[:,:2],np.ones(len(xyz))))
    for _ in range(5):
        if selected.sum()<100: return None
        coeff = np.linalg.lstsq(design[selected],xyz[selected,2],rcond=None)[0]
        selected &= np.abs(xyz[:,2]-design@coeff)<.025
    return (xyz[:,2]-design@coeff)/np.sqrt(1+np.sum(coeff[:2]**2))


def contradictions(candidates, candidate_times, origins, ends, measured, frame_ids,
                   epsilons=(.005,.01,.02), end_margin=.03):
    directions = ends-origins
    lengths = np.linalg.norm(directions,axis=1)
    valid = lengths>.1
    origins,ends,directions,lengths,measured,frame_ids = [v[valid] for v in
        (origins,ends,directions,lengths,measured,frame_ids)]
    directions /= lengths[:,None]
    centre = np.median(origins,axis=0)
    origin_spread = np.max(np.linalg.norm(origins-centre,axis=1))
    tree = cKDTree(directions)
    values = []
    for point, stamp in zip(candidates, candidate_times):
        offset = point-centre
        distance = np.linalg.norm(offset)
        angular_radius = min(2., 2*(max(epsilons)+origin_spread)/max(distance-origin_spread,.05))
        indices = np.asarray(tree.query_ball_point(offset/distance,angular_radius),dtype=int)
        rel = point-origins[indices]
        along = np.einsum('ij,ij->i',rel,directions[indices])
        perpendicular = np.linalg.norm(rel-along[:,None]*directions[indices],axis=1)
        beyond = (along>0)&(along+end_margin<lengths[indices])&(measured[indices]>stamp)
        within_window = measured[indices]<=stamp+300000000
        eligible = beyond&within_window
        report=[]
        for epsilon in epsilons:
            hit = eligible&(perpendicular<=epsilon)
            source_frames = np.unique(frame_ids[indices][hit])
            report.append({'epsilon_m':epsilon,'rays':int(hit.sum()),'independent_frames':len(source_frames),
                           'first_after_ms':float((measured[indices][hit].min()-stamp)/1e6) if hit.any() else None})
        values.append(report)
    return values


def main():
    from rclpy.serialization import deserialize_message
    from sensor_msgs.msg import PointCloud2
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--capture',type=Path,required=True)
    parser.add_argument('--output',type=Path,required=True)
    parser.add_argument('--start',type=float,default=1.)
    parser.add_argument('--duration',type=float,default=18.)
    parser.add_argument('--every',type=int,default=5)
    args=parser.parse_args()
    args.output.mkdir(parents=True,exist_ok=False)
    meta=json.loads((args.capture/'summary.json').read_text())
    begin=meta['first_receipt_ns']+round(args.start*1e9)
    end=begin+round(args.duration*1e9)
    frames=[]
    dbpath=args.capture/'capture.sqlite3'
    with sqlite3.connect(f'file:{dbpath}?mode=ro',uri=True) as db:
        for stamp,data in db.execute('select stamp,data from messages where topic=? and stamp>=? and stamp<=? order by stamp',
                                    ('/cloud_registered_obstacle_rays',begin,end+400000000)):
            message=deserialize_message(data,PointCloud2)
            a=cloud_array(message)
            frames.append((stamp,a))
    if len(frames)<5: raise RuntimeError('insufficient point-specific ray diagnostics')
    counts=collections.Counter()
    evidence=[]
    for index,(stamp,a) in enumerate(frames):
        if stamp>end or index%args.every:continue
        xyz=xyz_array(a);origins=xyz_array(a,('ray_x','ray_y','ray_z'))
        height=fit_world_floor(xyz,origins)
        if height is None:counts['floor_fit_failed']+=1;continue
        radius=np.linalg.norm((xyz-origins)[:,:2],axis=1)
        select=(radius>=.30)&(radius<=.65)&(height>=.05)&(height<.20)
        selected=np.flatnonzero(select)
        generation=np.unique(a['source_generation'])
        assert len(generation)==1
        nearby=[b for t,b in frames[index:index+5] if t<=stamp+400000000 and
                np.all(b['source_generation']==generation[0])]
        rays=np.concatenate(nearby)
        report=contradictions(xyz[selected],stamp_array(a,'m')[selected],
             xyz_array(rays,('ray_x','ray_y','ray_z')),xyz_array(rays),
             stamp_array(rays,'m'),stamp_array(rays,'frame'))
        counts['audited_frames']+=1;counts['candidate_returns']+=len(selected)
        for i,r in zip(selected,report):
            for result in r:
                if result['independent_frames']>=2:counts[f"contradicted_at_{result['epsilon_m']}"]+=1
            evidence.append({'frame':int(stamp_array(a,'frame')[i]),'point_index':int(a['point_index'][i]),
                             'measured':int(stamp_array(a,'m')[i]),'radius':float(radius[i]),
                             'height':float(height[i]),'xyz':xyz[i].tolist(),'evidence':r})
    summary={'window_s':[args.start,args.start+args.duration],'every':args.every,'counts':dict(counts),
             'capture_sha256':digest(dbpath),'script_sha256':digest(Path(__file__)),
             'limits':['No consumer uses this hypothetical rejection. It does not establish false-return truth.',
                       'The 5/10/20 mm ray corridors are hypotheses, not validated sensor uncertainty bounds.',
                       'A two-frame contradiction is not proof of empty space for an arbitrarily thin obstacle.',
                       'Exact measured ray origins and generation boundaries are used; no frame-end origin approximation.']}
    (args.output/'summary.json').write_text(json.dumps(summary,indent=2))
    (args.output/'returns.json').write_text(json.dumps(evidence,indent=2))
    print(json.dumps(summary,indent=2))


if __name__=='__main__':main()
