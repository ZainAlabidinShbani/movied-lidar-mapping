"""Measurement operators for already associated, calibrated feature observations."""

from dataclasses import dataclass

import numpy as np


@dataclass(frozen=True)
class Plane:
    normal: np.ndarray
    offset: float
    support: int


def _xyz(points):
    points = np.asarray(points, dtype=float)
    if points.ndim != 2 or points.shape[1] != 3 or not np.isfinite(points).all():
        raise ValueError('expected finite XYZ points')
    return points


def _fit_plane(points):
    center = points.mean(axis=0)
    _, singular, axes = np.linalg.svd(points - center, full_matrices=False)
    if singular[1] < 1e-8:
        raise ValueError('plane support is collinear')
    normal = axes[-1]
    dominant = np.argmax(abs(normal))
    if normal[dominant] < 0:
        normal = -normal
    return Plane(normal, -float(normal @ center), len(points))


def fit_plane(points, tolerance, *, seed=42, trials=96, min_support=6):
    """Fit a plane with seeded RANSAC and a least-squares inlier refit."""
    points = _xyz(points)
    if not np.isfinite(tolerance) or tolerance <= 0 or min_support < 3 or trials < 1:
        raise ValueError('invalid plane fitting parameters')
    if len(points) < min_support:
        return None

    rng = np.random.default_rng(seed)
    best = None
    best_score = (min_support - 1, -np.inf)
    for _ in range(trials):
        a, b, c = points[rng.choice(len(points), 3, replace=False)]
        normal = np.cross(b - a, c - a)
        length = np.linalg.norm(normal)
        if length < 1e-8:
            continue
        residual = abs((points - a) @ (normal / length))
        mask = residual <= tolerance
        score = (int(mask.sum()), -float(residual[mask].sum()))
        if score > best_score:
            best, best_score = mask, score
    if best is None:
        return None
    try:
        return _fit_plane(points[best])
    except ValueError:
        return None


def _unit(vector, size):
    vector = np.asarray(vector, dtype=float)
    if vector.shape != (size,) or not np.isfinite(vector).all():
        raise ValueError('bad direction')
    length = np.linalg.norm(vector)
    if length <= 1e-8:
        raise ValueError('zero direction')
    return vector / length


def _intersect(plane, origin, direction):
    denominator = plane.normal @ direction
    if abs(denominator) < 1e-6:
        return None
    return float(-(plane.normal @ origin + plane.offset) / denominator)


def corridor_section(left, right, center, cross_direction):
    """Intersect opposing wall planes along a horizontal corridor section."""
    origin = np.asarray(center, dtype=float)
    if origin.shape != (3,) or not np.isfinite(origin).all():
        raise ValueError('bad section origin')
    direction = np.append(_unit(cross_direction, 2), 0.0)
    a, b = (_intersect(wall, origin, direction) for wall in (left, right))
    if a is None or b is None or a * b >= 0:
        return None
    return abs(a - b), origin + a * direction, origin + b * direction


def door_clearance(face, stop, center, width_direction, *, verified_door_state):
    """Measure an observed face-to-stop section with a verified leaf state."""
    if not verified_door_state:
        return None
    return corridor_section(face, stop, center, width_direction)


def protrusion_extent(cluster, wall, floor, into_path):
    """Measure projection and vertical extent of a pre-associated cluster."""
    cluster = _xyz(cluster)
    if len(cluster) < 3 or abs(floor.normal[2]) < 0.5:
        return None
    orientation = np.sign(wall.normal @ np.append(_unit(into_path, 2), 0.0))
    if not orientation:
        return None
    depth = orientation * (cluster @ wall.normal + wall.offset)
    height = (cluster @ floor.normal + floor.offset) / floor.normal[2]
    return float(np.max(depth)), float(np.min(height)), float(np.max(height))


def ramp_grades(plane, travel):
    """Compute signed longitudinal and cross grade in a gravity-aligned frame."""
    if abs(plane.normal[2]) < 0.5:
        return None
    tangent = _unit(travel, 2)
    cross = np.array([-tangent[1], tangent[0]])
    gradient = -plane.normal[:2] / plane.normal[2]
    return float(100 * gradient @ tangent), float(100 * gradient @ cross)


def step_rise(before, after, edge_xy):
    """Evaluate treads at the same XY position to avoid bias from background slope."""
    edge = np.asarray(edge_xy, dtype=float)
    if edge.shape != (2,) or not np.isfinite(edge).all():
        raise ValueError('bad threshold position')
    if min(abs(before.normal[2]), abs(after.normal[2])) < 0.5:
        return None
    lower, upper = (-(plane.normal[:2] @ edge + plane.offset) / plane.normal[2]
                    for plane in (before, after))
    return float(upper - lower)
