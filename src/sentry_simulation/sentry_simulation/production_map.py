"""Generate a static fixture map in the observed initial odom/map frame.

SDF geometry is used only to construct the fixture's prior map. No ground truth is
fed into LIO, TF, terrain, or navigation during motion. Outside the arena is unknown.
"""
import json
import math
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
import yaml


def write_map(world_path, output, yaw, tx, ty, *, world_bytes=None):
    if not all(math.isfinite(v) for v in (yaw, tx, ty)):
        raise ValueError('map transform must be finite')
    output = Path(output)
    boxes = []
    # Planned fixtures supply the exact bytes they verified; a second open here
    # could otherwise map different geometry after the reference hash check.
    raw = Path(world_path).read_bytes() if world_bytes is None else world_bytes
    for model in ET.fromstring(raw).findall('world/model'):
        if model.get('name') == 'ground':
            continue
        pose = [float(v) for v in model.findtext('pose', '0 0 0 0 0 0').split()]
        if model.findtext('static') != 'true':
            raise ValueError('fixture prior requires static models')
        for link in model.findall('link'):
            link_pose = [float(v) for v in link.findtext('pose', '0 0 0 0 0 0').split()]
            for collision in link.findall('collision'):
                size = collision.findtext('geometry/box/size')
                if not size:
                    raise ValueError('fixture map only supports static boxes')
                if collision.find('pose') is not None or any(abs(v) > 1e-9 for v in pose[3:] + link_pose[3:]):
                    raise ValueError('fixture map does not silently ignore rotated/offset collisions')
                sx, sy, _ = map(float, size.split())
                boxes.append((model.get('name') + '/' + link.get('name'),
                              pose[0] + link_pose[0], pose[1] + link_pose[1], sx / 2, sy / 2))
    resolution, width = .05, 480
    origin = -width * resolution / 2
    coordinates = origin + (np.arange(width) + .5) * resolution
    x, y = np.meshgrid(coordinates, coordinates[::-1])
    c, s = math.cos(yaw), math.sin(yaw)
    wx = c * (x - tx) + s * (y - ty)
    wy = -s * (x - tx) + c * (y - ty)
    grid = np.full((width, width), 205, dtype=np.uint8)
    grid[(abs(wx) < 8.) & (abs(wy) < 8.)] = 254
    # Include any touched pixel; conservative half-diagonal covers rotated raster cells.
    margin = resolution / math.sqrt(2)
    for _, bx, by, hx, hy in boxes:
        grid[(abs(wx - bx) <= hx + margin) & (abs(wy - by) <= hy + margin)] = 0
    (output / 'fixture.pgm').write_bytes(f'P5\n{width} {width}\n255\n'.encode() + grid.tobytes())
    path = output / 'fixture.yaml'
    path.write_text(yaml.safe_dump(dict(image='fixture.pgm', resolution=resolution,
        origin=[origin, origin, 0.], negate=0, occupied_thresh=.65, free_thresh=.196)))
    metadata = dict(world=str(world_path), world_to_map=dict(yaw=yaw, tx=tx, ty=ty),
                    boxes=boxes, boundary='Synthetic prior; initial fixed transform only, no runtime ground-truth localization.')
    (output / 'map_identity.json').write_text(json.dumps(metadata, indent=2) + '\n')
    return path
