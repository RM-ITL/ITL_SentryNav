#!/usr/bin/env python3
"""Export a bounded map-frame PCD from a stopped recording; never install it as a production map."""
import argparse
import hashlib
import json
from pathlib import Path
import sqlite3

import numpy as np

from evidence.navigation import read_run


def rigid_matrix(transform):
    q=transform.rotation
    x,y,z,w=np.array([q.x,q.y,q.z,q.w],float)
    norm=np.linalg.norm([x,y,z,w])
    if not np.isfinite(norm) or norm<1e-6: raise ValueError('Invalid map transform quaternion')
    x,y,z,w=np.array([x,y,z,w])/norm
    matrix=np.eye(4)
    matrix[:3,:3]=[[1-2*(y*y+z*z),2*(x*y-z*w),2*(x*z+y*w)],
                  [2*(x*y+z*w),1-2*(x*x+z*z),2*(y*z-x*w)],
                  [2*(x*z-y*w),2*(y*z+x*w),1-2*(x*x+y*y)]]
    matrix[:3,3]=[transform.translation.x,transform.translation.y,transform.translation.z]
    if not np.isfinite(matrix).all(): raise ValueError('Nonfinite map transform')
    return matrix


def xyz_points(message):
    fields = {field.name: field for field in message.fields}
    if any(name not in fields or fields[name].datatype != 7 or fields[name].count != 1 for name in ('x', 'y', 'z')):
        raise ValueError('Registered cloud must contain scalar FLOAT32 x/y/z')
    if message.point_step <= 0 or message.row_step < message.width * message.point_step:
        raise ValueError('Invalid PointCloud2 strides')
    if len(message.data) < message.height * message.row_step:
        raise ValueError('Truncated PointCloud2 payload')
    if any(fields[name].offset + 4 > message.point_step for name in ('x', 'y', 'z')):
        raise ValueError('Point field extends past point_step')
    arrays = [np.ndarray((message.height, message.width), dtype='>f4' if message.is_bigendian else '<f4',
                        buffer=message.data, offset=fields[name].offset,
                        strides=(message.row_step, message.point_step)).ravel() for name in ('x', 'y', 'z')]
    points = np.column_stack(arrays).astype(float)
    return points[np.isfinite(points).all(axis=1)]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('run', type=Path)
    parser.add_argument('--output', type=Path, required=True, help='New directory, outside source run')
    parser.add_argument('--cloud-frame-alias', default='', help='Explicit registered-cloud alias for odom, e.g. camera_init')
    parser.add_argument('--start', type=float, default=0.)
    parser.add_argument('--end', type=float, default=1e9)
    parser.add_argument('--voxel', type=float, default=.15)
    parser.add_argument('--max-frames', type=int, default=200)
    parser.add_argument('--stride', type=int, default=1)
    args = parser.parse_args()
    if (not np.isfinite([args.start,args.end,args.voxel]).all() or args.start < 0 or args.end <= args.start
            or args.voxel <= 0 or args.max_frames < 1 or args.stride < 1):
        parser.error('Invalid bounds')
    if args.output.exists() or args.output.resolve().is_relative_to(args.run.resolve()):
        parser.error('Output must be a new directory outside the input recording')
    from rclpy.serialization import deserialize_message
    from sensor_msgs.msg import PointCloud2
    from tf2_msgs.msg import TFMessage
    data = read_run(args.run)
    if data['decode_errors']:
        raise ValueError('Recording has navigation/TF decode errors')
    map_from_odom = None
    for shard in data['validation']['声明分片']:
        with sqlite3.connect((args.run/'bag'/shard).resolve().as_uri()+'?mode=ro&immutable=1',uri=True) as db:
            for topic,payload in db.execute('SELECT t.name,m.data FROM messages m JOIN topics t ON m.topic_id=t.id WHERE t.name IN (?,?)',('/tf','/tf_static')):
                for tf in deserialize_message(payload,TFMessage).transforms:
                    if tf.child_frame_id!='odom':continue
                    if tf.header.frame_id!='map' or topic!='/tf_static':
                        raise ValueError('PCD export requires a unique static map->odom mapping-session transform')
                    matrix=rigid_matrix(tf.transform)
                    if map_from_odom is not None and not np.allclose(matrix,map_from_odom,atol=1e-9,rtol=0.):
                        raise ValueError('Conflicting map->odom transforms')
                    map_from_odom=matrix
    if map_from_odom is None: raise ValueError('Mapping-session map->odom transform is missing')
    selected = []; voxels = {}; eligible = 0
    for shard in data['validation']['声明分片']:
        path = args.run/'bag'/shard
        with sqlite3.connect(path.resolve().as_uri()+'?mode=ro&immutable=1',uri=True) as db:
            rows = db.execute('SELECT m.timestamp,m.data FROM messages m JOIN topics t ON m.topic_id=t.id '
                              'WHERE t.name=? ORDER BY m.timestamp',('/cloud_registered',))
            for receipt,payload in rows:
                message = deserialize_message(payload,PointCloud2)
                stamp = message.header.stamp.sec+message.header.stamp.nanosec*1e-9
                if not args.start <= stamp-data['t0'] <= args.end: continue
                eligible += 1
                if (eligible-1)%args.stride or len(selected)>=args.max_frames: continue
                frame = 'odom' if args.cloud_frame_alias and message.header.frame_id==args.cloud_frame_alias else message.header.frame_id
                if frame not in ('odom','map'): raise ValueError('Registered cloud needs odom/map frame or explicit numeric odom alias')
                points = xyz_points(message)
                if not len(points) or np.max(np.abs(points))>1e6: raise ValueError('Empty or implausible cloud')
                if frame=='odom': points=points@map_from_odom[:3,:3].T+map_from_odom[:3,3]
                keys = np.floor(points/args.voxel).astype(np.int64)
                _, indices = np.unique(keys,axis=0,return_index=True)
                for index in indices: voxels.setdefault(tuple(keys[index]),points[index])
                if len(voxels)>500000: raise ValueError('Export exceeds the bounded 500000-voxel budget')
                selected.append({'stamp':stamp,'receipt':receipt*1e-9,'input_frame':message.header.frame_id,'alias_to_odom':frame!=message.header.frame_id})
    if len(voxels)<20: raise ValueError('Insufficient finite map points')
    for name,expected in data['source_files'].items():
        from evidence.inventory import file_digest
        if file_digest(args.run/'bag'/name)!=expected: raise ValueError('Recording changed during export')
    args.output.mkdir(parents=True)
    points = np.array(list(voxels.values()))
    target = args.output/'map.pcd'
    np.savetxt(target,points,fmt='%.7f',comments='',header=(
        'VERSION .7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\n'
        f'WIDTH {len(points)}\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS {len(points)}\nDATA ascii'))
    manifest = {'frame':'map','map_from_odom':map_from_odom.tolist(),'points':len(points),'voxel':args.voxel,'frames':selected,
                'source':str(args.run.resolve()),'source_files':data['source_files'],
                'sha256':hashlib.sha256(target.read_bytes()).hexdigest(),'installed':False,
                'limits':['Registered LIO map, not independent geometry truth.',
                          'PCD must be associated with this mapping coordinate origin; do not pair it with an unrelated occupancy map.']}
    (args.output/'manifest.json').write_text(json.dumps(manifest,ensure_ascii=False,indent=2)+'\n')
    print(json.dumps({'points':len(points),'frames':len(selected),'output':str(target)}))


if __name__=='__main__':main()
