"""Bounded voxel samples with optional acquisition-time hit persistence."""

from bisect import bisect_left
from math import isfinite

import numpy as np


class VoxelCloud:
    def __init__(self, size, limit, min_hits, window_s):
        if min_hits < 1 or not isfinite(window_s) or window_s <= 0:
            raise ValueError('voxel_min_hits and voxel_window_s must be positive')
        self.size = size
        self.limit = limit
        self.min_hits = min_hits
        self.window_ns = round(window_s * 1e9)
        if self.window_ns < 1:
            raise ValueError('voxel_window_s must represent at least one nanosecond')
        self.samples = {}
        self.last_prune = 0
        self._cached = None  # points() result while nothing changed (min_hits == 1)

    def observe(self, points, stamp, source, latest):
        cutoff = latest - self.window_ns
        filtered = self.min_hits > 1
        if filtered and stamp < cutoff:
            return False
        if filtered and latest - self.last_prune >= min(self.window_ns, 1_000_000_000):
            self.samples = {key: value for key, value in self.samples.items()
                            if value[0][0] >= cutoff}
            self.last_prune = latest

        keys, first = np.unique(
            np.floor(points / self.size).astype(np.int32), axis=0, return_index=True)
        order = (stamp, source)
        changed = False
        for key_array, index in zip(keys, first):
            key = tuple(key_array)
            sample = self.samples.get(key)
            if sample is None:
                if len(self.samples) >= self.limit:
                    continue
                self.samples[key] = (order, points[index].copy(), [stamp] if filtered else None)
                changed = True
            elif filtered:
                previous, point, hits = sample
                index_hit = bisect_left(hits, stamp)
                if index_hit == len(hits) or hits[index_hit] != stamp:
                    hits.insert(index_hit, stamp)
                    if len(hits) > self.min_hits:
                        hits.pop(0)
                if order > previous:
                    self.samples[key] = (order, points[index].copy(), hits)
            elif order < sample[0]:
                self.samples[key] = (order, points[index].copy(), None)
                changed = True
        if changed:
            self._cached = None
        return filtered or changed

    def points(self, latest):
        if self.min_hits == 1:
            # Without hit filtering the result does not depend on `latest`, so reuse
            # it until observe() changes a sample: sorting ~260k keys costs ~0.25 s.
            if self._cached is None:
                self._cached = self._points(latest)
            return self._cached
        return self._points(latest)

    def _points(self, latest):
        cutoff = latest - self.window_ns
        points = []
        for key in sorted(self.samples):
            _, point, hits = self.samples[key]
            if hits is None or (len(hits) == self.min_hits and hits[0] >= cutoff):
                points.append(point)
        return np.asarray(points, dtype=np.float32).reshape(-1, 3)
