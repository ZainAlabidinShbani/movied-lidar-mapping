"""Map memory for the live twin: a 3D voxel map and the files of a saved map.

VoxelMap keeps one representative point per voxel and counts how often each
voxel was seen. Only voxels seen at least min_hits times are exported, which
drops single-frame noise (dust, glossy-floor mirror points, a person walking
through).

save_map() writes one session directory and replaces its files atomically on
every save, so an autosave never leaves a half-written map behind:

    map.pgm, map.yaml     2D occupancy grid (nav2 map_server format)
    cloud.ply             3D voxel map, binary PLY with colour, map frame
                          (green, darker low and lighter high: map_colours)
    trajectory.csv        robot poses in the map frame
    map_info.json         frame, sizes, explored area, distance driven
    slam_posegraph.*      slam_toolbox pose graph (written by slam_toolbox)
"""

import csv
from datetime import datetime, timezone
import json
import math
import os
from pathlib import Path
import tempfile

import numpy as np

from .survey_report import write_grid


# The remembered 3D map is green: dark at the floor, light at 2.5 m.
MAP_DARK_GREEN = (20, 90, 40)
MAP_LIGHT_GREEN = (170, 255, 170)
MAP_COLOUR_TOP_M = 2.5


def map_colours(points):
    """(N, 3) uint8 RGB: green shaded by height."""
    z = np.asarray(points, dtype=np.float64).reshape(-1, 3)[:, 2]
    t = np.clip(z / MAP_COLOUR_TOP_M, 0.0, 1.0)[:, None]
    dark, light = np.array(MAP_DARK_GREEN), np.array(MAP_LIGHT_GREEN)
    return np.round(dark + (light - dark) * t).astype(np.uint8)


def write_coloured_cloud(path, points):
    points = np.asarray(points, dtype=np.float32).reshape(-1, 3)
    data = np.empty(len(points), dtype=[('xyz', '<f4', 3), ('rgb', 'u1', 3)])
    data['xyz'] = points
    data['rgb'] = map_colours(points)
    with path.open('wb') as ply:
        ply.write((
            'ply\nformat binary_little_endian 1.0\n'
            f'element vertex {len(points)}\n'
            'property float x\nproperty float y\nproperty float z\n'
            'property uchar red\nproperty uchar green\nproperty uchar blue\nend_header\n'
        ).encode('ascii'))
        ply.write(data.tobytes())


_BITS = 21
_OFFSET = 1 << (_BITS - 1)
_MASK = (1 << _BITS) - 1


class VoxelMap:
    def __init__(self, size=0.05, limit=4_000_000, min_hits=2):
        if size <= 0 or limit < 1 or min_hits < 1:
            raise ValueError('voxel size, limit and min_hits must be positive')
        self.size = float(size)
        self.limit = int(limit)
        self.min_hits = int(min_hits)
        self.keys = np.empty(0, dtype=np.int64)        # sorted
        self.points = np.empty((0, 3), dtype=np.float32)
        self.hits = np.empty(0, dtype=np.uint16)
        self.full = False

    def __len__(self):
        return len(self.keys)

    def _keys(self, points):
        cells = np.floor(points / self.size).astype(np.int64) + _OFFSET
        inside = ((cells >= 0) & (cells <= _MASK)).all(axis=1)
        cells = cells[inside]
        return (cells[:, 0] << (2 * _BITS)) | (cells[:, 1] << _BITS) | cells[:, 2], inside

    def add(self, points):
        """Insert points (N, 3); returns the number of new voxels."""
        points = np.asarray(points, dtype=np.float64).reshape(-1, 3)
        points = points[np.isfinite(points).all(axis=1)]
        if not len(points):
            return 0
        keys, inside = self._keys(points)
        points = points[inside]
        keys, first = np.unique(keys, return_index=True)
        pos = np.searchsorted(self.keys, keys)
        known = pos < len(self.keys)
        known[known] = self.keys[pos[known]] == keys[known]
        seen = pos[known]
        self.hits[seen] = np.minimum(self.hits[seen].astype(np.int32) + 1, 65535)
        new = np.flatnonzero(~known)
        room = self.limit - len(self.keys)
        if len(new) > room:
            new = new[:max(room, 0)]
            self.full = True
        if len(new):
            self.keys = np.insert(self.keys, pos[new], keys[new])
            self.points = np.insert(self.points, pos[new],
                                    points[first[new]].astype(np.float32), axis=0)
            self.hits = np.insert(self.hits, pos[new], np.ones(len(new), dtype=np.uint16))
        return len(new)

    def cloud(self):
        """Exported points: voxels seen at least min_hits times."""
        return self.points[self.hits >= self.min_hits]


def replace_file(path, write):
    """Write through a temporary file in the same directory, then rename."""
    handle, staging = tempfile.mkstemp(prefix=f'.{path.name}.', dir=path.parent)
    os.close(handle)
    staging = Path(staging)
    try:
        write(staging)
        staging.chmod(0o644)          # mkstemp makes 0600; maps are meant to be shared
        os.replace(staging, path)
    finally:
        staging.unlink(missing_ok=True)


def new_session_dir(root):
    root = Path(root).expanduser()
    stamp = datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%SZ')
    session = root / f'map_{stamp}'
    session.mkdir(parents=True, exist_ok=False)
    return session


def path_length(trajectory):
    """Driven distance in metres over [(stamp_ns, x, y, z, qx, qy, qz, qw), ...]."""
    if len(trajectory) < 2:
        return 0.0
    xy = np.array([pose[1:3] for pose in trajectory])
    return float(np.hypot(*np.diff(xy, axis=0).T).sum())


def save_map(session, frame, base_frame, grid, cloud, trajectory, extra=None):
    """Write (or overwrite) every map file in `session`. Returns the info dict."""
    session = Path(session)
    session.mkdir(parents=True, exist_ok=True)
    info = {
        'saved_utc': datetime.now(timezone.utc).isoformat(timespec='seconds'),
        'frame_id': frame,
        'base_frame': base_frame,
        'cloud_points': int(len(cloud)),
        'trajectory_poses': len(trajectory),
        'distance_driven_m': round(path_length(trajectory), 2),
    }
    if grid is not None:
        cells = np.asarray(grid.data, dtype=np.int8)
        area = grid.info.resolution ** 2
        info.update({
            'grid_width': grid.info.width, 'grid_height': grid.info.height,
            'grid_resolution_m': grid.info.resolution,
            'free_area_m2': round(float((cells == 0).sum()) * area, 1),
            'occupied_area_m2': round(float((cells > 0).sum()) * area, 1),
        })

        with tempfile.TemporaryDirectory(prefix='.grid-', dir=session) as staging:
            image = Path(staging) / 'map.pgm'
            write_grid(image, grid)           # also writes map.yaml next to it
            os.replace(image, session / 'map.pgm')
            os.replace(image.with_suffix('.yaml'), session / 'map.yaml')
    replace_file(session / 'cloud.ply', lambda path: write_coloured_cloud(path, cloud))

    def trajectory_file(path):
        with path.open('w', newline='', encoding='utf-8') as file:
            writer = csv.writer(file)
            writer.writerow(('stamp_ns', 'frame', 'child_frame', 'x_m', 'y_m', 'z_m',
                             'qx', 'qy', 'qz', 'qw'))
            for stamp, *pose in trajectory:
                writer.writerow((stamp, frame, base_frame, *(f'{v:.4f}' for v in pose)))
    replace_file(session / 'trajectory.csv', trajectory_file)
    if (session / 'slam_posegraph.posegraph').exists():
        info['slam_posegraph'] = 'slam_posegraph.posegraph'
    info.update(extra or {})
    replace_file(session / 'map_info.json', lambda path: path.write_text(
        json.dumps(info, indent=2) + '\n', encoding='utf-8'))
    return info


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
