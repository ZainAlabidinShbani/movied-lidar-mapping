"""Sample a ROS map raster at the centers of another raster in the same frame."""

import numpy as np


def world_xy(columns, rows, shape):
    """Shape is (origin_x, origin_y, yaw, resolution)."""
    x, y, yaw, resolution = shape
    c, s = np.cos(yaw), np.sin(yaw)
    return (x + resolution * (c * columns - s * rows),
            y + resolution * (s * columns + c * rows))


def grid_xy(x, y, shape):
    ox, oy, yaw, resolution = shape
    c, s = np.cos(yaw), np.sin(yaw)
    return ((c * (x - ox) + s * (y - oy)) / resolution,
            (-s * (x - ox) + c * (y - oy)) / resolution)


def align(raster, source, target_size, target):
    rows, columns = np.indices(target_size)
    x, y = world_xy(columns + 0.5, rows + 0.5, target)
    sc, sr = grid_xy(x, y, source)
    sc, sr = np.floor(sc).astype(int), np.floor(sr).astype(int)
    valid = (sc >= 0) & (sr >= 0) & (sc < raster.shape[1]) & (sr < raster.shape[0])
    output = np.full(target_size, -1, dtype=np.int16)
    output[valid] = raster[sr[valid], sc[valid]]
    return output
