"""Estimate a LiDAR's height, roll and pitch from the floor it sees.

The floor is the dominant near-horizontal plane in the sensor's own frame.
Its unit normal, oriented toward the sensor, is the "up" direction u in the
sensor frame. For a mount R = Rz(yaw) Ry(pitch) Rx(roll) (URDF fixed-axis rpy)
on a base whose z axis is vertical:

    u = R^T e_z = (-sin(pitch), sin(roll) cos(pitch), cos(roll) cos(pitch))

so pitch = -asin(u_x) and roll = atan2(u_y, u_z). The distance from the sensor
origin to the plane is its height above the floor. Yaw and x/y are not
observable from the floor and must come from a tape measurement.
"""

from dataclasses import dataclass
import math

import numpy as np

from .extrinsics import wrap_angle


@dataclass
class Plane:
    normal: np.ndarray  # unit vector, oriented so the sensor origin is on its + side
    distance: float     # sensor origin to plane, metres
    inliers: int
    rms: float


@dataclass
class Mount:
    height: float
    roll: float         # full roll, near +-pi when inverted
    pitch: float
    upside_down: bool
    roll_residual: float  # roll after removing the pi of an inverted mount


def fit_plane(points):
    """Least-squares plane through points; returns (unit normal, offset d) with n.p + d = 0."""
    centroid = points.mean(axis=0)
    _, _, vt = np.linalg.svd(points - centroid, full_matrices=False)
    normal = vt[-1]
    return normal, -float(normal @ centroid)


def ransac_horizontal_planes(points, *, max_tilt_deg=35.0, threshold=0.03,
                             iterations=600, max_planes=3, min_inliers=200, seed=0):
    """Find up to max_planes planes whose normal is within max_tilt of the sensor z axis.

    Each plane's inliers are removed before searching for the next one, so a
    floor and a ceiling (or a table top) come back as separate candidates.
    Planes are oriented so the sensor origin lies on the positive side.
    """
    rng = np.random.default_rng(seed)
    cos_tilt = math.cos(math.radians(max_tilt_deg))
    remaining = np.asarray(points, dtype=np.float64)
    planes = []
    while len(planes) < max_planes and len(remaining) >= max(3, min_inliers):
        best = None
        for _ in range(iterations):
            sample = remaining[rng.choice(len(remaining), 3, replace=False)]
            normal = np.cross(sample[1] - sample[0], sample[2] - sample[0])
            norm = np.linalg.norm(normal)
            if norm < 1e-9:
                continue
            normal /= norm
            if abs(normal[2]) < cos_tilt:
                continue
            d = -float(normal @ sample[0])
            mask = np.abs(remaining @ normal + d) < threshold
            count = int(mask.sum())
            if best is None or count > best[0]:
                best = (count, mask)
        if best is None or best[0] < min_inliers:
            break
        mask = best[1]
        normal, d = fit_plane(remaining[mask])
        # Refit once on the refined plane's own inliers.
        mask = np.abs(remaining @ normal + d) < threshold
        normal, d = fit_plane(remaining[mask])
        if abs(normal[2]) >= cos_tilt:
            if d < 0:
                normal, d = -normal, -d
            residual = remaining[mask] @ normal + d
            planes.append(Plane(normal, d, int(mask.sum()),
                                float(np.sqrt(np.mean(residual ** 2)))))
        remaining = remaining[~mask]
    return planes


def choose_floor(planes, min_share=0.3):
    """The closest plane among those with at least min_share of the best plane's inliers.

    A low robot-mounted sensor is much closer to the floor than to the ceiling,
    and a table top rarely collects as many returns as the floor.
    """
    if not planes:
        return None
    most = max(plane.inliers for plane in planes)
    return min((plane for plane in planes if plane.inliers >= min_share * most),
               key=lambda plane: plane.distance)


def mount_from_floor(plane):
    up = plane.normal / np.linalg.norm(plane.normal)
    pitch = -math.asin(max(-1.0, min(1.0, float(up[0]))))
    roll = math.atan2(float(up[1]), float(up[2]))
    upside_down = up[2] < 0
    residual = wrap_angle(roll - math.pi) if upside_down else roll
    return Mount(plane.distance, roll, pitch, bool(upside_down), residual)


def prepare_points(clouds, *, min_range=0.3, max_range=8.0, max_points=80000, seed=0):
    """Stack clouds, drop no-return zeros and out-of-range points, subsample."""
    points = np.vstack([cloud for cloud in clouds if len(cloud)]) if clouds else np.empty((0, 3))
    if not len(points):
        return points
    distance = np.linalg.norm(points, axis=1)
    points = points[(distance >= min_range) & (distance <= max_range)]
    if len(points) > max_points:
        points = points[np.random.default_rng(seed).choice(len(points), max_points, replace=False)]
    return points


def gravity_up(accels):
    """Mean accelerometer direction at rest; an accelerometer reads +1 g upward."""
    mean = np.mean(np.asarray(accels, dtype=np.float64), axis=0)
    return mean / np.linalg.norm(mean), float(np.linalg.norm(mean))


def yaml_snippet(mount, parent='raphael_base_link', frame='raphael_livox_rf_laser'):
    return '\n'.join([
        'live:',
        '  lidar:',
        f'    parent: {parent}',
        f'    frame: {frame}',
        f'    xyz: [TAPE_X, TAPE_Y, {mount.height:.3f}]  # z from floor fit',
        f'    rpy: [{mount.roll_residual:.4f}, {mount.pitch:.4f}, TAPE_YAW]'
        '  # roll, pitch from floor fit',
        f'    upside_down: {"true" if mount.upside_down else "false"}',
    ])
