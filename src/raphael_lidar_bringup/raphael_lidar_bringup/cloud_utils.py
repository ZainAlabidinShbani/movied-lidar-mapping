"""Decode PointCloud2 x/y/z regardless of the other fields' types.

sensor_msgs_py.read_points_numpy() asserts that every field has the same
datatype. Livox clouds mix float32 x/y/z/intensity with uint8 tag/line and a
float64 timestamp at an unaligned offset, so it fails on them.
"""

import numpy as np
from sensor_msgs.msg import PointField


_NUMPY_TYPES = {
    PointField.INT8: 'i1', PointField.UINT8: 'u1',
    PointField.INT16: 'i2', PointField.UINT16: 'u2',
    PointField.INT32: 'i4', PointField.UINT32: 'u4',
    PointField.FLOAT32: 'f4', PointField.FLOAT64: 'f8',
}


def cloud_xyz(msg, finite_only=True):
    """Return an (N, 3) float64 array of the cloud's x, y, z."""
    fields = {field.name: field for field in msg.fields}
    missing = [name for name in 'xyz' if name not in fields]
    if missing:
        raise ValueError(f'PointCloud2 has no {", ".join(missing)} field')
    count = msg.width * msg.height
    if not count or not msg.point_step:
        return np.empty((0, 3))
    order = '>' if msg.is_bigendian else '<'
    dtype = np.dtype({
        'names': ['x', 'y', 'z'],
        'formats': [order + _NUMPY_TYPES[fields[name].datatype] for name in 'xyz'],
        'offsets': [fields[name].offset for name in 'xyz'],
        'itemsize': msg.point_step,
    })
    rows = np.frombuffer(bytes(msg.data), dtype=dtype, count=count) if msg.height == 1 else \
        np.concatenate([
            np.frombuffer(bytes(msg.data), dtype=dtype, count=msg.width,
                          offset=row * msg.row_step)
            for row in range(msg.height)])
    points = np.column_stack([rows['x'], rows['y'], rows['z']]).astype(np.float64)
    if finite_only:
        points = points[np.isfinite(points).all(axis=1)]
    return points


def outside_box(points, box_min, box_max):
    """Mask of points outside the axis-aligned box [box_min, box_max] (same frame)."""
    lo = np.asarray(box_min, dtype=np.float64)
    hi = np.asarray(box_max, dtype=np.float64)
    if lo.shape != (3,) or hi.shape != (3,) or np.any(lo >= hi):
        raise ValueError(f'invalid box {box_min} .. {box_max}')
    inside = np.all((points >= lo) & (points <= hi), axis=1)
    return ~inside
