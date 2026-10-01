"""Planar spatial/time alignment for offline evidence; no ROS graph or extrapolation."""

from bisect import bisect_left, bisect_right
from dataclasses import dataclass
from functools import cached_property
import math

import numpy as np


def yaw_from_quaternion(x, y, z, w):
    values = (x, y, z, w)
    if not all(math.isfinite(v) for v in values) or abs(sum(v*v for v in values) - 1.) > 1e-5:
        raise ValueError('Invalid quaternion')
    # Spatial comparisons below are explicitly 2D; never discard a real roll/pitch.
    if abs(x) > 1e-6 or abs(y) > 1e-6:
        raise ValueError('Non-planar transform')
    return math.atan2(2*w*z, 1-2*z*z)


@dataclass
class Transform:
    x: float = 0.
    y: float = 0.
    yaw: float = 0.

    def apply(self, xy):
        points = np.asarray(xy, dtype=float)
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        return points @ np.array([[c, s], [-s, c]]) + np.array([self.x, self.y])

    def inverse(self):
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        return Transform(-c*self.x-s*self.y, s*self.x-c*self.y, -self.yaw)

    def compose(self, earlier):
        x, y = self.apply([earlier.x, earlier.y])
        return Transform(float(x), float(y), self.yaw + earlier.yaw)


class TransformSeries:
    def __init__(self, records, max_age=.5):
        self.max_age = max_age
        self.static, self.dynamic, self.ambiguous = {}, {}, set()
        parents = {}
        for row in sorted(records, key=lambda row: row.get('bag_stamp', row['stamp'])):
            key = (row['parent'], row['child'])
            parents.setdefault(row['child'], set()).add(row['parent'])
            transform = Transform(*row['xy_yaw'])
            if row['static']:
                old = self.static.get(key)
                if old and (math.hypot(old.x-transform.x, old.y-transform.y) > 1e-8 or
                            abs(math.atan2(math.sin(old.yaw-transform.yaw), math.cos(old.yaw-transform.yaw))) > 1e-8):
                    self.ambiguous.add(key)
                self.static[key] = transform
            else:
                previous = self.dynamic.get(key, [])
                if previous and row['stamp'] < previous[-1][0]:
                    self.ambiguous.add(key)
                if previous and row['stamp'] == previous[-1][0]:
                    old = previous[-1][1]
                    if math.hypot(old.x-transform.x, old.y-transform.y) > 1e-8 or abs(
                            math.atan2(math.sin(old.yaw-transform.yaw), math.cos(old.yaw-transform.yaw))) > 1e-8:
                        self.ambiguous.add(key)
                self.dynamic.setdefault(key, []).append((row['stamp'], transform))
        self.ambiguous.update(key for key in set(self.static) | set(self.dynamic)
                              if len(parents[key[1]]) > 1)
        self.times = {}
        for key, values in self.dynamic.items():
            values.sort(key=lambda row: row[0])
            self.times[key] = [row[0] for row in values]
        self.ambiguous.update(set(self.static) & set(self.dynamic))

    def lookup(self, source, target, stamp):
        if not isinstance(source, str) or not source.strip() or not isinstance(target, str) or not target.strip():
            return None
        if source == target:
            return Transform()
        graph = {}
        for key in set(self.static) | set(self.dynamic):
            if key in self.ambiguous:
                continue
            transform = self.static.get(key)
            if key in self.dynamic:
                index = bisect_right(self.times[key], stamp) - 1
                if index < 0 or stamp - self.times[key][index] > self.max_age:
                    continue
                transform = self.dynamic[key][index][1]
            parent, child = key
            graph.setdefault(child, []).append((parent, transform))
            graph.setdefault(parent, []).append((child, transform.inverse()))
        pending, seen = [(source, Transform())], {source}
        while pending:
            frame, accumulated = pending.pop(0)
            for next_frame, edge in graph.get(frame, []):
                if next_frame in seen:
                    continue
                combined = edge.compose(accumulated)
                if next_frame == target:
                    return combined
                seen.add(next_frame)
                pending.append((next_frame, combined))
        return None


class PoseSeries:
    def __init__(self, rows, max_gap=.3):
        self.rows, self.max_gap = rows, max_gap
        self.times = [row['stamp'] for row in rows]
        self.regressions = sum(b <= a for a, b in zip(self.times, self.times[1:]))

    def at(self, stamp):
        if self.regressions or not self.rows or stamp < self.times[0] or stamp > self.times[-1]:
            return None
        index = bisect_left(self.times, stamp)
        if index < len(self.times) and self.times[index] == stamp:
            row = self.rows[index]
            return np.array([row['x'], row['y']]), row['frame'], 0.
        if index == 0 or index == len(self.times):
            return None
        left, right = self.rows[index-1], self.rows[index]
        gap = right['stamp'] - left['stamp']
        if gap > self.max_gap or left['frame'] != right['frame']:
            return None
        fraction = (stamp-left['stamp']) / gap
        xy = (1-fraction)*np.array([left['x'], left['y']]) + fraction*np.array([right['x'], right['y']])
        return xy, left['frame'], min(stamp-left['stamp'], right['stamp']-stamp)


@dataclass
class Grid:
    stamp: float
    bag_stamp: float
    frame: str
    resolution: float
    origin: Transform
    data: np.ndarray
    static: bool = False

    def __post_init__(self):
        if self.data.ndim != 2 or 0 in self.data.shape or not math.isfinite(self.resolution) or self.resolution <= 0:
            raise ValueError('Invalid grid dimensions/resolution')
        if not np.isfinite([self.origin.x, self.origin.y, self.origin.yaw]).all():
            raise ValueError('Invalid grid origin')
        if self.static:
            valid = np.all((self.data >= -1) & (self.data <= 100))
        else:
            valid = np.all((self.data >= 0) & (self.data <= 255))
        if not valid:
            raise ValueError('Grid values outside ROS representation')

    def cells(self, xy):
        points = np.asarray(xy, dtype=float).reshape(-1, 2)
        local = self.origin.inverse().apply(points)
        finite = np.isfinite(local).all(axis=1)
        valid = (finite & (local[:, 0] >= 0) & (local[:, 0] < self.data.shape[1]*self.resolution) &
                 (local[:, 1] >= 0) & (local[:, 1] < self.data.shape[0]*self.resolution))
        safe = np.where(valid[:, None], local, 0.)
        ij = np.floor(safe / self.resolution).astype(np.int64)
        valid &= (ij[:, 0] < self.data.shape[1]) & (ij[:, 1] < self.data.shape[0])
        values = np.full(len(points), -999, dtype=np.int16)
        values[valid] = self.data[ij[valid, 1], ij[valid, 0]]
        return values, valid

    @cached_property
    def obstacle_centres(self):
        occupied = self.data >= 65 if self.static else self.data == 254
        cells = np.argwhere(occupied)[:, ::-1]
        return self.origin.apply((cells + .5) * self.resolution)


def match_grid(grids, stamp, maximum_age=3., causal=False):
    if not grids:
        return None
    times = [grid.stamp for grid in grids]
    index = bisect_right(times, stamp)
    candidates = ([grids[index-1]] if index else [])
    if not causal and index < len(grids):
        candidates.append(grids[index])
    selected = min(candidates, key=lambda grid: abs(grid.stamp-stamp)) if candidates else None
    return selected if selected and abs(selected.stamp-stamp) <= maximum_age else None


def command_statistics(rows, start, end, reversal_threshold=.03, max_gap=.3):
    selected = [row for row in rows if start <= row['t'] <= end]
    if not selected:
        return {'count': 0, 'speed_percentiles': None, 'zero_fraction': None,
                'reversals_gt90': None, 'max_gap_s': None}
    values = np.array([[row['vx'], row['vy'], row['wz']] for row in selected])
    finite = np.isfinite(values).all(axis=1)
    speed = np.linalg.norm(values[:, :2], axis=1)
    times = np.array([row['t'] for row in selected])
    gaps = np.diff(times)
    reversals = ((np.sum(values[1:, :2]*values[:-1, :2], axis=1) < 0) &
                 (speed[1:] > reversal_threshold) & (speed[:-1] > reversal_threshold) &
                 (gaps <= max_gap) & finite[1:] & finite[:-1])
    return {'count': len(selected), 'nonfinite_count': int((~finite).sum()),
            'speed_percentiles': np.percentile(speed[finite], [10, 50, 90]).tolist() if finite.any() else None,
            'zero_fraction': float(np.mean(finite & (speed < 1e-6) & (np.abs(values[:, 2]) < 1e-6))),
            'reversals_gt90': int(reversals.sum()), 'max_gap_s': float(gaps.max()) if len(gaps) else None,
            'pairs_skipped_for_gap': int((gaps > max_gap).sum())}
