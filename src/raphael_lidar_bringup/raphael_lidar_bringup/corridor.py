"""Ground truth and ray geometry for the offline corridor."""

import numpy as np


HALF_WIDTH = 1.20
DOOR_HALF_WIDTH = 0.55
PROTRUSION = 0.30
PROTRUSION_X = (1.45, 2.15)
STATIONS = (
    ('west', -3.20, 2 * HALF_WIDTH),
    ('before_door', -1.60, 2 * HALF_WIDTH),
    ('protrusion', 1.80, 2 * HALF_WIDTH - PROTRUSION),
    ('east', 3.20, 2 * HALF_WIDTH),
)

# Ordered interior boundary. The door opens into a shallow recess.
VERTICES = (
    (-5.0, -HALF_WIDTH), (PROTRUSION_X[0], -HALF_WIDTH),
    (PROTRUSION_X[0], -HALF_WIDTH + PROTRUSION),
    (PROTRUSION_X[1], -HALF_WIDTH + PROTRUSION),
    (PROTRUSION_X[1], -HALF_WIDTH), (5.0, -HALF_WIDTH), (5.0, HALF_WIDTH),
    (DOOR_HALF_WIDTH, HALF_WIDTH), (DOOR_HALF_WIDTH, 2.0),
    (-DOOR_HALF_WIDTH, 2.0), (-DOOR_HALF_WIDTH, HALF_WIDTH), (-5.0, HALF_WIDTH),
)


def cross_2d(a, b):
    return a[..., 0] * b[..., 1] - a[..., 1] * b[..., 0]


def wall_distances(origin, directions, vertices):
    """Return each ray's nearest forward intersection with the polygon."""
    starts = np.asarray(vertices)
    segments = np.roll(starts, -1, axis=0) - starts
    rays = directions[:, None, :]
    relative = starts - origin
    denominator = cross_2d(rays, segments)
    nonparallel = np.abs(denominator) > 1e-10
    distance = np.full(denominator.shape, np.inf)
    fraction = np.full_like(distance, np.inf)
    np.divide(cross_2d(relative, segments), denominator, out=distance, where=nonparallel)
    np.divide(cross_2d(relative, rays), denominator, out=fraction, where=nonparallel)
    hits = nonparallel & (distance > 0) & (fraction >= 0) & (fraction <= 1)
    return np.min(np.where(hits, distance, np.inf), axis=1)
