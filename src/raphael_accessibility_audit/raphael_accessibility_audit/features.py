"""Associate jambs, leaf panels, intrusions and repeated floor observations."""

from itertools import product

import numpy as np

from raphael_perception_3d.geometry import door_clearance, protrusion_extent, step_rise
from raphael_perception_3d.persistence import SurfaceEvidence

from .model import Measurement
from .sections import fit_patch, ground_patch


def detect_doors(sections, spatial):
    """Find a bounded, bilateral neck and require independent leaf support."""
    for i, current in enumerate(sections):
        station, floor, walls, width = current
        if width is None or not 0.55 <= width[0] <= 1.65:
            continue
        # A door candidate must narrow on both sides, with wider sections on
        # either side. A one-sided pinch stays a corridor/protrusion finding.
        before = [item for item in sections[max(0, i - 14):i] if item[3] is not None
                  and 0.4 <= station.distance - item[0].distance <= 1.8]
        after = [item for item in sections[i + 1:i + 15] if item[3] is not None
                 and 0.4 <= item[0].distance - station.distance <= 1.8]
        if not before or not after:
            continue
        bounds = station.project(np.stack(width[1:]))[1]
        neighbors = [max(window, key=lambda item: item[3][0]) for window in (before, after)]
        if not all(
            abs(other[0].tangent @ station.tangent) > 0.93
            and all(np.array([-1, 1]) * (
                station.project(np.stack(other[3][1:]))[1] - bounds) >= 0.08)
            for other in neighbors
        ):
            continue
        points = spatial.query(station.point[:2], 2.2)
        along, cross = station.project(points)
        height = points[:, 2] - floor
        # Require supporting points at both lateral returns of the portal.
        shoulders = [
            points[(abs(along) <= 0.25) & (sign * (cross - edge) >= 0.035)
                   & (sign * (cross - edge) <= 0.45) & (height > 0.25) & (height < 1.9)]
            for sign, edge in zip((-1, 1), bounds)]
        if any(len(part) < 8 or np.ptp(station.project(part)[1]) < 0.09 for part in shoulders):
            continue
        # Coalesce neighboring stations at the same aperture.
        yield station, floor, walls, bounds, points, width[0]


def door_measurement(candidate):
    station, floor, walls, bounds, points, opening = candidate
    along, cross = station.project(points)
    height = points[:, 2] - floor
    center = np.r_[station.point[:2], floor + 0.9]
    core = ((cross > bounds[0] + 0.045) & (cross < bounds[1] - 0.045)
            & (height >= 0.22) & (height <= 1.9))
    closed, panel = fit_patch(points[core & (abs(along) <= 0.22)], 0.02)
    if (closed is not None and abs(closed.normal[2]) < 0.20
            and abs(closed.normal[:2] @ station.tangent) > 0.94
            and len(panel) >= 12
            and np.ptp(station.project(panel)[1]) >= 0.70 * opening
            and np.ptp(panel[:, 2]) >= 0.55):
        return Measurement('door_width', center, None, 'm', reason='Leaf is closed',
                           details={'door_state': 'closed', 'jamb_opening_m': opening})

    leaf_candidates = []
    for swing in (-1, 1):
        for side, sign in enumerate((1, -1)):
            from_hinge = sign * (cross - bounds[side])
            mask = ((swing * along > 0.15) & (swing * along <= 1.10)
                    & (from_hinge >= -0.07) & (from_hinge <= 0.83 * opening)
                    & (height >= 0.22) & (height <= 1.9))
            leaf, panel = fit_patch(points[mask], 0.02)
            if leaf is None or abs(leaf.normal[2]) > 0.20 or len(panel) < 12:
                continue
            longitudinal, _ = station.project(panel)
            denominator = leaf.normal[:2] @ station.cross
            if (np.ptp(longitudinal) < 0.25 or np.ptp(panel[:, 2]) < 0.55
                    or abs(denominator) < 0.20):
                continue
            hinge = -(leaf.normal @ center + leaf.offset) / denominator
            if abs(hinge - bounds[side]) > 0.16 or np.min(abs(longitudinal)) > 0.32:
                continue
            angle = float(np.degrees(np.arctan2(abs(denominator),
                                               abs(leaf.normal[:2] @ station.tangent))))
            leaf_candidates.append((len(panel), side, angle, leaf, panel))

    details = {'door_state': 'unknown', 'jamb_opening_m': opening}
    if not leaf_candidates:
        return Measurement('door_width', center, None, 'm',
                           reason='Jamb candidate without a distinguishable leaf', details=details)
    _, side, angle, leaf, panel = max(leaf_candidates, key=lambda item: item[0])
    ambiguous = any(candidate[1] != side and candidate[0] >= 0.8 * len(panel)
                    for candidate in leaf_candidates)
    details['leaf_angle_deg'] = angle
    if ambiguous:
        return Measurement('door_width', center, None, 'm',
                           reason='Competing leaf planes on opposing jambs', details=details)
    if angle < 80:
        details['door_state'] = 'ajar'
        return Measurement('door_width', center, None, 'm',
                           reason='Leaf angle does not support a 90 degree clearance', details=details)
    details['door_state'] = 'open'
    other, stop_points = walls[1 - side]
    lower = max(panel[:, 2].min(), stop_points[:, 2].min())
    upper = min(panel[:, 2].max(), stop_points[:, 2].max())
    if lower > upper:
        return Measurement('door_width', center, None, 'm',
                           reason='Leaf and stop have no shared measured height', details=details)
    center[2] = np.clip(center[2], lower, upper)
    clearance = door_clearance(leaf, other, center, station.cross, verified_door_state=True)
    if clearance is None:
        return Measurement('door_width', center, None, 'm',
                           reason='Leaf and stop do not bound the route center', details=details)
    details['endpoints'] = [point.tolist() for point in clearance[1:]]
    return Measurement('door_width', center, float(clearance[0]), 'm', 0.025, details=details)


def inward_distance(points, wall, reference):
    sign = np.sign(reference @ wall.normal + wall.offset)
    return sign * (points @ wall.normal + wall.offset)


def connected_clusters(points, voxel=0.09):
    if not len(points):
        return
    cells = {}
    for i, key in enumerate(np.floor(points / voxel).astype(int)):
        cells.setdefault(tuple(key), []).append(i)
    offsets = tuple(product((-1, 0, 1), repeat=3))
    while cells:
        key, indices = cells.popitem()
        work = [key]
        support = 0
        while work:
            x, y, z = work.pop()
            support += 1
            for dx, dy, dz in offsets:
                candidate = x + dx, y + dy, z + dz
                nearby = cells.pop(candidate, None)
                if nearby is not None:
                    work.append(candidate)
                    indices.extend(nearby)
        if support >= 4 and len(indices) >= 8:
            yield points[indices]


def measure_obstacles(regions):
    encroaching = []
    for station, floor, walls, points in regions:
        along, _ = station.project(points)
        height = (points @ floor.normal + floor.offset) / floor.normal[2]
        mask = (abs(along) <= 0.35) & (height >= 0.04) & (height <= 2.10)
        for wall in walls:
            mask &= inward_distance(points, wall, station.point) > 0.055
        if mask.any():
            encroaching.append(points[mask])
    if not encroaching:
        return

    for cluster in connected_clusters(np.unique(np.concatenate(encroaching), axis=0)):
        low, high = cluster.min(axis=0), cluster.max(axis=0)
        center = (low + high) / 2
        station, floor, walls, _ = min(
            regions, key=lambda item: np.linalg.norm(item[0].point[:2] - center[:2]))
        wall = min(walls, key=lambda side: float(np.min(inward_distance(cluster, side, station.point))))
        distance = inward_distance(cluster, wall, station.point)
        into_path = np.sign(station.point @ wall.normal + wall.offset) * wall.normal[:2]
        measurement = protrusion_extent(cluster, wall, floor, into_path)
        if measurement is None:
            continue
        depth, clearance, top = measurement
        attached = float(distance.min()) <= 0.20
        label = 'protrusion_depth' if attached else 'obstacle_depth'
        details = {'floor_clearance_m': clearance, 'floor_clearance_uncertainty_m': 0.035,
                   'top_height_m': top, 'box_min': low.tolist(), 'box_max': high.tolist(),
                   'wall_association': 'near_wall' if attached else 'freestanding'}
        yield Measurement(label, center, depth, 'm', 0.035, details=details)
        yield Measurement('floor_clearance', center, clearance, 'm', 0.035, details=details)


def tread_pair(points, station, base_height):
    pairs = [ground_patch(points, station, base_height, start, end, tolerance=0.006)
             for start, end in ((-0.44, -0.035), (0.035, 0.44))]
    if any(plane is None for plane, _ in pairs):
        return None
    return step_rise(pairs[0][0], pairs[1][0], station.point[:2])


def persistent_rise(station, observations, settings):
    """Estimate rise from repeated, persistent returns in individual acquisitions."""
    evidence = SurfaceEvidence(min_hits=3, persistence_s=0.15)
    local_frames = []
    for stamp, points in observations:
        delta = points[:, :2] - station.point[:2]
        close = ((abs(delta[:, 0]) < 0.8) & (abs(delta[:, 1]) < 0.8)
                 & (abs(points[:, 2] - station.point[2] + settings.base_height_m) <= 0.35))
        local = points[close]
        if not len(local):
            continue
        keys = [tuple(key) for key in np.rint(local / (0.065, 0.065, 0.008)).astype(int)]
        evidence.observe((stamp - observations[0][0]) / 1e9, keys, ())
        local_frames.append((local, keys))
    persistent = evidence.persistent_voxels()
    rises = []
    for local, keys in local_frames:
        supported = local[[key in persistent for key in keys]]
        value = tread_pair(supported, station, settings.base_height_m)
        if value is not None:
            rises.append(value * 1000)
    if len(rises) < 3:
        return None
    rng = np.random.default_rng(42)
    boot = np.median(rng.choice(rises, size=(1000, len(rises)), replace=True), axis=1)
    value = float(np.median(rises))
    low, high = np.percentile(boot, (2.5, 97.5))
    half_width = float(max(value - low, high - value) + settings.step_error_floor_mm)
    return value, half_width, len(rises)
