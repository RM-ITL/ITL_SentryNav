#!/usr/bin/env python3
"""Audit a proposed angular/range exclusion against recorded raw MID360 returns.

This is an offline diagnostic, not an online self-filter or an obstacle labeler.
A return's height above a fitted plane does not establish its physical cause.
"""
import argparse
import collections
import json
import math
from pathlib import Path
import sqlite3
import time

import numpy as np
import yaml
from replay_near_cloud import cloud_array, digest, ns


def mask(xyz, bounds=(38.0, 48.0, .50, .72)):
    radius = np.hypot(xyz[:, 0], xyz[:, 1])
    distance = np.linalg.norm(xyz, axis=1)
    elevation = np.degrees(np.arctan2(xyz[:, 2], radius))
    # Rounded outward from the other agent's 59-source observation. This is a
    # hypothesis being measured, not a recommended production configuration.
    return (elevation >= bounds[0]) & (elevation <= bounds[1]) & (distance >= bounds[2]) & (distance <= bounds[3])


def fit_floor(xyz, admitted):
    radius = np.hypot(xyz[:, 0], xyz[:, 1])
    select = admitted & (radius > .65) & (radius < 1.7) & (xyz[:, 2] > .4) & (xyz[:, 2] < .7)
    # Same nominal inverted-mount plane selection as the existing raw-source
    # audit. Outlier rejection is for geometric reference only.
    design = np.column_stack((xyz[:, :2], np.ones(len(xyz))))
    for _ in range(5):
        if select.sum() <= 100:
            return None
        coeff = np.linalg.lstsq(design[select], xyz[select, 2], rcond=None)[0]
        residual = xyz[:, 2] - design @ coeff
        select &= np.abs(residual) < .025
    if select.sum() <= 100:
        return None
    height = (design @ coeff - xyz[:, 2]) / np.sqrt(1 + (coeff[:2] ** 2).sum())
    return height, coeff, int(select.sum())


def run(args):
    from rclpy.serialization import deserialize_message
    from sensor_msgs.msg import PointCloud2
    from livox_ros_driver2.msg import CustomMsg
    info = yaml.safe_load((args.bag / 'metadata.yaml').read_text())['rosbag2_bagfile_information']
    shards = [args.bag / p for p in info['relative_file_paths']]
    if set(shards) != set(args.bag.glob('*.db3')):
        raise RuntimeError('shard set does not match metadata')
    beam = json.loads(args.evidence.read_text())['beam_rows']
    source_xyz = np.asarray([p['xyz'] for p in beam])
    source_radius = np.hypot(source_xyz[:, 0], source_xyz[:, 1])
    source_el = np.degrees(np.arctan2(source_xyz[:, 2], source_radius))
    source_mask = mask(source_xyz)
    source_distance = np.linalg.norm(source_xyz, axis=1)
    exact_bounds = (float(source_el.min())-1e-9, float(source_el.max())+1e-9,
                    float(source_distance.min())-1e-9, float(source_distance.max())+1e-9)
    exact_counts = collections.Counter()
    seen_frames = set()
    rows = []
    counts = collections.Counter()
    crosschecks = []
    last_report = time.monotonic()
    histogram = np.zeros((60, 60), dtype=np.int64)
    filtered_histogram = np.zeros_like(histogram)
    radius_edges = np.linspace(.25, .85, 61)
    height_edges = np.linspace(-.05, .25, 61)
    source_hashes = {str(p): digest(p) for p in shards}
    for shard in shards:
        with sqlite3.connect(f'file:{shard}?mode=ro', uri=True) as db:
            topic_ids = dict(db.execute('select name,id from topics'))
            tid = topic_ids['/livox/lidar/pointcloud']
            custom_id = topic_ids['/livox/lidar']
            for receipt, payload in db.execute('select timestamp,data from messages where topic_id=? order by timestamp', (tid,)):
                msg = deserialize_message(payload, PointCloud2)
                if ns(msg.header.stamp) in seen_frames:
                    raise RuntimeError('duplicate raw measurement frame')
                seen_frames.add(ns(msg.header.stamp))
                points = cloud_array(msg)
                xyz = np.column_stack([points[k] for k in ('x', 'y', 'z')]).astype(np.float64)
                r = np.hypot(xyz[:, 0], xyz[:, 1])
                d = np.linalg.norm(xyz, axis=1)
                admitted = (np.isfinite(xyz).all(axis=1) & (points['line'] < 4) &
                            ((points['tag'] & 63) == 0) & (d >= .5) & (d <= 100.0))
                cylinder = (r <= .361) & (xyz[:, 2] >= .310) & (xyz[:, 2] <= .520)
                admitted &= ~cylinder
                removed = admitted & mask(xyz)
                exact_removed = admitted & mask(xyz, exact_bounds)
                exact_counts['removed'] += int(exact_removed.sum())
                counts.update(raw_points=len(xyz), geometry_admissible=int(admitted.sum()),
                              proposed_mask_removed=int(removed.sum()))
                # Verify the convenience PointCloud2 view against the actual
                # CustomMsg channel at a fixed sampling interval, all points.
                if len(rows) % 100 == 0:
                    found = False
                    for custom_receipt, blob in db.execute(
                            'select timestamp,data from messages where topic_id=? and timestamp between ? and ? order by timestamp',
                            (custom_id, receipt-100000000, receipt+100000000)):
                        custom = deserialize_message(blob, CustomMsg)
                        if ns(custom.header.stamp) != ns(msg.header.stamp):
                            continue
                        actual = np.asarray([(p.x,p.y,p.z,p.tag,p.line) for p in custom.points])
                        expected = np.column_stack((xyz, points['tag'], points['line']))
                        if custom.point_num != len(xyz) or not np.array_equal(actual, expected):
                            raise RuntimeError('raw PointCloud2 and CustomMsg differ')
                        crosschecks.append(ns(msg.header.stamp))
                        found = True
                        break
                    if not found:
                        raise RuntimeError('no matching raw CustomMsg for sampled frame')
                row = {'frame_ns': ns(msg.header.stamp), 'admitted': int(admitted.sum()),
                       'removed': int(removed.sum())}
                fitted = fit_floor(xyz, admitted)
                if fitted is None:
                    counts['floor_fit_unavailable_frames'] += 1
                else:
                    height, coeff, support = fitted
                    near = admitted & (r >= .30) & (r <= .55)
                    elevated = near & (height >= .05) & (height < .20)
                    floor_like = admitted & (np.abs(height) < .025)
                    counts['floor_fit_frames'] += 1
                    exact_counts['fresh_near_elevated_removed'] += int((elevated & exact_removed).sum())
                    exact_counts['floor_like_removed'] += int((floor_like & exact_removed).sum())
                    exact_counts['frames_with_fresh_near_elevated_after_mask'] += bool((elevated & ~exact_removed).any())
                    counts['frames_with_fresh_near_elevated'] += bool(elevated.any())
                    counts['fresh_near_elevated'] += int(elevated.sum())
                    counts['fresh_near_elevated_removed'] += int((elevated & removed).sum())
                    counts['floor_like'] += int(floor_like.sum())
                    counts['floor_like_removed'] += int((floor_like & removed).sum())
                    counts['frames_with_fresh_near_elevated_after_mask'] += bool((elevated & ~removed).any())
                    row.update(floor_coeff=coeff.tolist(), floor_support=support,
                               elevated=int(elevated.sum()), elevated_removed=int((elevated & removed).sum()),
                               floor_removed=int((floor_like & removed).sum()))
                    histogram += np.histogram2d(r[admitted],height[admitted],bins=(radius_edges,height_edges))[0].astype(np.int64)
                    filtered_histogram += np.histogram2d(r[removed],height[removed],bins=(radius_edges,height_edges))[0].astype(np.int64)
                rows.append(row)
                if time.monotonic() - last_report > 15:
                    print(json.dumps({'frames':len(rows),'counts':dict(counts)}),flush=True)
                    last_report = time.monotonic()
    # Counterexamples are physically possible locations, not fabricated sensor
    # detections. Whether the real assembly occludes them is still unverified.
    examples = []
    for radius, height in ((.50,.05),(.50,.10),(.42,.15)):
        xyz = np.array([[radius,0.,.52-height]])
        examples.append({'radius_m':radius,'ground_height_m':height,'lidar_xyz':xyz[0].tolist(),
                         'slant_m':float(np.linalg.norm(xyz)),
                         'elevation_deg':math.degrees(math.atan2(xyz[0,2],radius)),
                         'excluded':bool(mask(xyz)[0]), 'excluded_exact_bounds':bool(mask(xyz, exact_bounds)[0]),
                         'outside_reference_body_radius_0_321177':radius > .321177})
    summary = {'bag_shards_sha256':source_hashes,'reference_sha256':digest(args.evidence),
               'script_sha256':digest(Path(__file__)), 'frames':len(rows),'counts':dict(counts),
               'custommsg_crosschecked_frames':crosschecks,
               'proposed_mask':{'elevation_deg':[38.,48.], 'slant_m':[.50,.72], 'azimuth':'all'},
               'exact_59_source_envelope':{'elevation_deg':list(exact_bounds[:2]),
                                           'slant_m':list(exact_bounds[2:]),'counts':dict(exact_counts)},
               'known_sources':{'count':len(beam),'removed':int(source_mask.sum()),
                                'radius_m':[float(source_radius.min()),float(source_radius.max())],
                                'elevation_deg':[float(source_el.min()),float(source_el.max())]},
               'possible_real_obstacle_counterexamples':examples,
               'limits':['Raw frame recurrence is independent of terrain caching, but does not identify physical cause.',
                         'Plane-based floor/elevated classes are geometric descriptions, not ground-truth obstacle labels.',
                         'The plane fit uses the existing nominal inverted-mount audit assumptions.',
                         'PointCloud2 view is crosschecked against CustomMsg at 100-frame intervals, not every frame.',
                         'This geometry admission audit does not reproduce the full sensor pipeline health/time gates.',
                         'Occlusion overlap and actual obstacle retention remain unverified. No production exclusion was enabled.']}
    (args.output/'summary.json').write_text(json.dumps(summary,indent=2))
    (args.output/'frames.json').write_text(json.dumps(rows,indent=2))
    np.savez_compressed(args.output/'histograms.npz',before=histogram,removed=filtered_histogram,
                        radius_edges=radius_edges,height_edges=height_edges)
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig, axes = plt.subplots(1,2,figsize=(11,4.4),layout='constrained')
    for ax, data, title in zip(axes,(histogram,filtered_histogram),('Raw admissible returns','Returns removed by proposed mask')):
        image=ax.pcolormesh(radius_edges,height_edges,np.log10(data.T+1),shading='auto',cmap='viridis')
        ax.axvline(.361,color='white',ls='--',lw=1)
        ax.set(xlabel='LiDAR horizontal radius (m)',ylabel='Height above fitted plane (m)',title=title)
        fig.colorbar(image,ax=ax,label='log10(return count + 1)')
    fig.savefig(args.output/'mask_geometry.png',dpi=180)
    plt.close(fig)
    print(json.dumps(summary),flush=True)


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--bag',type=Path,required=True)
    parser.add_argument('--evidence',type=Path,required=True)
    parser.add_argument('--output',type=Path,required=True)
    args=parser.parse_args()
    if args.output.exists():
        parser.error('refusing to overwrite evidence directory')
    args.output.mkdir(parents=True)
    try:
        run(args)
    except Exception as exc:
        (args.output/'failure.json').write_text(json.dumps({'error':str(exc)},indent=2))
        raise


if __name__ == '__main__':
    main()
