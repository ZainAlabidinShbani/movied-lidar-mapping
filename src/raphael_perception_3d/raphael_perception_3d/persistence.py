"""Track repeat hits in a fixed, bounded region of an immutable map revision."""

from math import isfinite


class SurfaceEvidence:
    def __init__(self, min_hits=3, persistence_s=1.0, clear_hits=3):
        if min_hits < 2 or clear_hits < 1 or not isfinite(persistence_s) or persistence_s <= 0:
            raise ValueError('invalid surface persistence parameters')
        self.min_hits = min_hits
        self.persistence_s = persistence_s
        self.clear_hits = clear_hits
        self.cells = {}
        self.last_stamp = float('-inf')

    def observe(self, stamp, occupied, ray_cleared, transient=()):
        """Consume one unique chronological observation of calibrated voxel IDs.

        Pass ray traversal cells only up to the first valid hit from each true
        sensor origin. Mask moving tracks before building this architectural
        input. Compute both sets within a bounded audit region of interest.
        """
        if not isfinite(stamp) or stamp <= self.last_stamp:
            raise ValueError('expected strictly increasing observation stamps')
        occupied = set(occupied)
        transient = set(transient)
        clear = set(ray_cleared) - occupied - transient
        self.last_stamp = stamp

        for voxel in occupied - transient:
            first, count, _, persistent = self.cells.get(voxel, (stamp, 0, 0, False))
            count = min(self.min_hits, count + 1)
            persistent |= count >= self.min_hits and stamp - first >= self.persistence_s
            self.cells[voxel] = (first, count, 0, persistent)

        for voxel in clear & self.cells.keys():
            first, count, misses, persistent = self.cells[voxel]
            if not persistent or misses + 1 >= self.clear_hits:
                del self.cells[voxel]
            else:
                self.cells[voxel] = (first, count, misses + 1, persistent)

    def persistent_voxels(self):
        return {voxel for voxel, (_, _, _, persistent) in self.cells.items() if persistent}
