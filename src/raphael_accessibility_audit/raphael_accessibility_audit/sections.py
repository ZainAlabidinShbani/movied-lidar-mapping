"""Sample the route and associate cross-sections with floor and wall surfaces."""

from dataclasses import dataclass
from itertools import product

import numpy as np

from raphael_perception_3d.geometry import corridor_section, fit_plane


class SpatialCloud:
    def __init__(self, cloud):
        self.points = cloud[np.isfinite(cloud).all(axis=1)]
        keys = np.floor(self.points[:, :2]).astype(int)
        _, group = np.unique(keys, axis=0, return_inverse=True)
        order = np.argsort(group, kind='stable')
        if len(order):
            chunks = np.split(order, np.flatnonzero(np.diff(group[order])) + 1)
            self.bins = {tuple(keys[chunk[0]]): chunk for chunk in chunks}
        else:
            self.bins = {}

    def query(self, xy, radius):
        lower = np.floor(xy - radius).astype(int)
        upper = np.floor(xy + radius).astype(int)
        cells = product(*(range(low, high + 1) for low, high in zip(lower, upper)))
        chunks = [self.bins[cell] for cell in cells if cell in self.bins]
        return self.points[np.concatenate(chunks)] if chunks else self.points[:0]


@dataclass(frozen=True)
class Station:
    distance: float
    point: np.ndarray
    tangent: np.ndarray

    @property
    def cross(self):
        return np.array([-self.tangent[1], self.tangent[0]])

    def project(self, points):
        delta = points[:, :2] - self.point[:2]
        return delta @ self.tangent, delta @ self.cross


def stations(route, interval):
    route = np.asarray(route, dtype=float)
    if route.ndim != 2 or route.shape[1] != 3 or not np.isfinite(route).all():
        raise ValueError('Expected a finite XYZ route')
    if len(route) < 2:
        return []
    length = np.linalg.norm(np.diff(route[:, :2], axis=0), axis=1)
    route = route[np.r_[True, length > 1e-5]]
    arc = np.r_[0.0, np.cumsum(length[length > 1e-5])]
    if arc[-1] < 0.05:
        return []

    def sample(distance):
        return np.array([np.interp(distance, arc, axis) for axis in route.T])

    result = []
    for distance in np.r_[np.arange(0, arc[-1] - 1e-7, interval), arc[-1]]:
        front = sample(distance + 0.20)
        back = sample(distance - 0.20)
        direction = front[:2] - back[:2]
        norm = np.linalg.norm(direction)
        if norm > 1e-6:
            result.append(Station(float(distance), sample(distance), direction / norm))
    return result


def fit_patch(points, tolerance, *, min_support=10):
    # Bound RANSAC cost without making selection depend on a random sample.
    if len(points) > 400:
        stride = np.linspace(0, len(points) - 1, 400, dtype=int)
        points = points[stride]
    plane = fit_plane(points, tolerance, trials=32, min_support=min_support)
    if plane is None:
        return None, points[:0]
    inliers = points[np.abs(points @ plane.normal + plane.offset) <= tolerance]
    return plane, inliers


def ground_patch(points, station, base_height, start=-0.55, end=0.55, tolerance=0.015):
    along, cross = station.project(points)
    expected_z = station.point[2] - base_height
    local = points[
        (along >= start) & (along <= end) & (abs(cross) <= 0.60)
        & (abs(points[:, 2] - expected_z) <= 0.35)]
    plane, _ = fit_patch(local, tolerance)
    if plane is None or abs(plane.normal[2]) < 0.85:
        return None, local[:0]
    inliers = local[np.abs(local @ plane.normal + plane.offset) <= tolerance]
    if len(inliers) < 0.65 * len(local):
        return None, inliers[:0]
    along, cross = station.project(inliers)
    if np.ptp(along) < min(0.18, (end - start) * 0.5) or np.ptp(cross) < 0.25:
        return None, inliers[:0]
    return plane, inliers


def floor_z(plane, xy):
    return float(-(plane.normal[:2] @ xy + plane.offset) / plane.normal[2])


def wall_planes(points, station, floor, *, window=0.22, far=False):
    along, across = station.project(points)
    height = points[:, 2] - floor
    walls = []
    for sign in (-1, 1):
        mask = ((abs(along) <= window) & (sign * across >= 0.22)
                & (sign * across <= 3.5) & (height >= 0.10) & (height <= 2.1))
        ordered = np.flatnonzero(mask)
        distance = sign * across[ordered]
        bins = np.floor(distance / 0.06).astype(int)
        peaks, counts = np.unique(bins, return_counts=True)
        wall = None
        peaks = peaks[counts >= 5]
        for peak in reversed(peaks) if far else peaks:
            group = ordered[abs(distance - (peak + 0.5) * 0.06) <= 0.065]
            plane, inliers = fit_patch(points[group], 0.035)
            if (plane is None or abs(plane.normal[:2] @ station.cross) < 0.90
                    or abs(plane.normal[2]) > 0.25 or len(inliers) < 10
                    or np.ptp(inliers[:, 2]) < 0.30):
                continue
            span = station.project(inliers)[0]
            min_span = 1.15 * window if far else min(0.12, window)
            if np.ptp(span) >= min_span and min(span) <= 0.07 and max(span) >= -0.07:
                wall = plane, inliers
                break
        walls.append(wall)
    return walls


def section_width(walls, station, floor):
    if any(wall is None for wall in walls):
        return None
    z_min = max(float(wall[1][:, 2].min()) for wall in walls)
    z_max = min(float(wall[1][:, 2].max()) for wall in walls)
    low, high = max(z_min, floor + 0.04), min(z_max, floor + 2.10)
    if high - low < 0.25:
        return None
    heights = np.linspace(low, high, 5)
    widths = [
        corridor_section(walls[0][0], walls[1][0], np.r_[station.point[:2], z], station.cross)
        for z in heights]
    valid = [width for width in widths if width is not None]
    return min(valid, key=lambda section: section[0]) if valid else None
