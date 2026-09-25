#!/usr/bin/env python3
"""Track the nine user-labelled false cells by exact original return identity.

The screenshot has a scene match, not an exact timestamp. Re-running LIO can
change coordinates; use (raw frame nanoseconds, original point index), never
assume that a cleared old map cell means a false return was removed.
"""
import argparse
import collections
import json
import sqlite3
from pathlib import Path
import numpy as np
import yaml
from replay_near_cloud import cloud_array, digest, ns


def run(args):
    from rclpy.serialization import deserialize_message
    from livox_ros_driver2.msg import CustomMsg
    from sensor_msgs.msg import PointCloud2
    from sentry_interfaces.msg import ObstacleCloudStatus
    reference=json.loads(args.reference.read_text())
    info=yaml.safe_load((args.bag/'metadata.yaml').read_text())['rosbag2_bagfile_information']
    shards=[args.bag/p for p in info['relative_file_paths']]
    sources={s['raw_header_ns']:s for c in reference['cells'] for p in c['terrain_points'] for s in p['source_matches']}
    raw={}
    hashes={str(p):digest(p) for p in shards}
    for shard in shards:
        with sqlite3.connect(f'file:{shard}?mode=ro',uri=True) as db:
            topic=db.execute('select id from topics where name=?',('/sensor/mid360/lidar',)).fetchone()[0]
            for frame,s in sources.items():
                receipt=int(s['raw_receipt']*1e9)
                for payload, in db.execute('select data from messages where topic_id=? and timestamp between ? and ?',
                                           (topic,receipt-50000000,receipt+50000000)):
                    msg=deserialize_message(payload,CustomMsg)
                    if ns(msg.header.stamp)==frame:
                        if frame in raw: raise RuntimeError('duplicate recorded source frame')
                        raw[frame]=msg
    if set(raw)!=set(sources): raise RuntimeError('missing original labelled raw source')
    fine={}
    terminal={}
    with sqlite3.connect(f'file:{args.capture/"capture.sqlite3"}?mode=ro',uri=True) as db:
        for topic,blob in db.execute('select topic,data from messages where topic in (?,?) and stamp between ? and ?',
                                    ('/cloud_registered_obstacles','/obstacle_cloud_status',min(sources),max(sources)+300000000)):
            if topic=='/obstacle_cloud_status':
                msg=deserialize_message(blob,ObstacleCloudStatus)
                frame=ns(msg.interval_start)
                if frame in sources and msg.diagnostic!='output_stale':
                    terminal[frame]={'diagnostic':msg.diagnostic,'healthy':msg.healthy,'complete':msg.complete,
                                     'registered_watermark':ns(msg.interval_end)}
            else:
                msg=deserialize_message(blob,PointCloud2)
                a=cloud_array(msg)
                frames=a['frame_sec'].astype(np.int64)*10**9+a['frame_nsec']
                for frame in np.unique(frames):
                    if int(frame) not in sources: continue
                    for p in a[frames==frame]:
                        key=(int(frame),int(p['point_index']))
                        if key in fine: raise RuntimeError('duplicate fine output identity')
                        fine[key]=[float(p[k]) for k in ('x','y','z')]
    comparison={}
    if args.comparison:
        for row in json.loads((args.comparison/'records.json').read_text()):
            comparison[row['stamp']]={t:row[t] for t in ('terrain_map','terrain_map_ext')}
    cells=[]
    counts=collections.Counter()
    for cell in reference['cells']:
        result={'cell_id':cell['id'],'recorded_world_xy':cell['center_world_xy'],
                'recorded_cost':cell['costmap_value'],'user_label':'false obstacle',
                'untraced_terrain_points':sum(not p['source_matches'] for p in cell['terrain_points']),
                'source_returns':[]}
        for point in cell['terrain_points']:
            for source in point['source_matches']:
                frame=source['raw_header_ns']
                msg=raw[frame]
                for offset,xyz in zip(source['source_offset_ns'],source['source_lidar_xyz']):
                    matched=[i for i,p in enumerate(msg.points) if p.offset_time==offset and
                             np.array_equal(np.asarray([p.x,p.y,p.z]),np.asarray(xyz))]
                    if len(matched)!=1: raise RuntimeError('source identity is not unique/exact')
                    index=matched[0]
                    p=msg.points[index]
                    key=(frame,index)
                    status=terminal.get(frame,{})
                    row={'frame_ns':frame,'point_index':index,'measurement_ns':frame+p.offset_time,
                         'raw_xyz':[p.x,p.y,p.z],'tag':p.tag,
                         'strict_tag_admitted':(p.tag & 63)==0,
                         'actual_fine_output_contains_return':key in fine,
                         'producer_status':status}
                    if key in fine: row['replayed_camera_init_xyz']=fine[key]
                    if status.get('registered_watermark') in comparison:
                        row['terrain_status']=comparison[status['registered_watermark']]
                    result['source_returns'].append(row)
                    counts['traced_source_returns']+=1
                    counts['strict_tag_rejected']+=(p.tag & 63)!=0
                    counts['actual_fine_retained']+=key in fine
        cells.append(result)
    counts['untraced_terrain_points']=sum(c['untraced_terrain_points'] for c in cells)
    summary={'reference_sha256':digest(args.reference),'bag_shards_sha256':hashes,
             'capture_sha256':digest(args.capture/'capture.sqlite3'), 'script_sha256':digest(Path(__file__)),
             'matched_scene':reference['matched_scene'],'counts':dict(counts),'cells':cells,
             'limits':['The user false label applies to the nine recorded cells; not every member of a mixed voxel is individually false.',
                       'One terrain point in cell 7 remains untraced in the reference.',
                       'Fine-cloud presence/removal is a source-level result, not a Nav2 success criterion.',
                       'If terrain is unavailable, no obstacle-reduction percentage is claimed.',
                       'The historical bag used a different tag policy and disabled self-filter; this is the current candidate profile.',
                       'These local hashes do not fill the historical missing remote hash manifest.']}
    (args.output/'summary.json').write_text(json.dumps(summary,indent=2))
    print(json.dumps({'counts':dict(counts),'cells':[{'id':c['cell_id'],'retained':sum(p['actual_fine_output_contains_return'] for p in c['source_returns']),
                                                    'traced':len(c['source_returns']),'untraced':c['untraced_terrain_points']} for c in cells]},indent=2))


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    for name in ('bag','reference','capture','output'): parser.add_argument('--'+name,type=Path,required=True)
    parser.add_argument('--comparison',type=Path)
    args=parser.parse_args()
    args.output.mkdir(exist_ok=False,parents=True)
    try: run(args)
    except Exception as exc:
        (args.output/'failure.json').write_text(json.dumps({'error':str(exc)},indent=2))
        raise


if __name__=='__main__': main()
