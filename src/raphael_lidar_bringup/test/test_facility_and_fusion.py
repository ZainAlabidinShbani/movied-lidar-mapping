import math

import numpy as np
import pytest

from raphael_lidar_bringup.facility_map import (
    CEILING_Z, PATROL_LENGTH_M, patrol_pose, raycast_facility,
)
from raphael_lidar_bringup.lidar_fusion import transform_points
from raphael_lidar_bringup.survey_report import measure_facility_widths


def test_patrol_loop_is_closed_continuous_and_collision_free():
    x0, y0, yaw0 = patrol_pose(0.0)
    x1, y1, yaw1 = patrol_pose(PATROL_LENGTH_M)
    assert x0 == pytest.approx(x1, abs=1e-4)
    assert y0 == pytest.approx(y1, abs=1e-4)
    assert yaw0 == pytest.approx(yaw1, abs=1e-4)

    angles = np.linspace(-np.pi, np.pi, 72, endpoint=False)
    dirs = np.column_stack((np.cos(angles), np.sin(angles), np.zeros_like(angles)))
    for s in np.linspace(0.0, PATROL_LENGTH_M, 250, endpoint=False):
        x, y, _ = patrol_pose(s)
        for z in (0.15, 0.40, 0.85, 1.50):
            clearance = float(raycast_facility(np.array([x, y, z]), dirs).min())
            assert clearance >= 0.50, f'Low clearance {clearance:.3f}m at s={s:.2f}, z={z}'


def test_facility_raycast_hits_3d_features_and_ramp():
    # Ray downward onto the ADA ramp at (11.0, -3.0): slope rises from z=0 at y=-4.6? No, y=-4.6.. -1.2
    # Wait: ramp rises from z=0.0 at y=-4.6 to z=0.30 at y=-1.2 -> at midpoint y=-2.9, z=0.15.
    down = np.array([[0.0, 0.0, -1.0]])
    d_ramp = raycast_facility(np.array([11.0, -2.9, 1.0]), down)[0]
    assert d_ramp == pytest.approx(0.85, abs=0.01)

    # Overhead ceiling beam in Central Spine at y=0.5 spans z=[2.38, CEILING_Z]
    up = np.array([[0.0, 0.0, 1.0]])
    d_beam = raycast_facility(np.array([0.0, 0.5, 1.0]), up)[0]
    assert d_beam == pytest.approx(1.38, abs=0.01)
    d_ceil = raycast_facility(np.array([0.0, 2.0, 1.0]), up)[0]
    assert d_ceil == pytest.approx(CEILING_Z - 1.0, abs=0.01)

    # Under conference table (height 0.76m) rays at z=0.35 pass freely across table center
    horiz = np.array([[1.0, 0.0, 0.0]])
    d_under = raycast_facility(np.array([-9.4, 5.4, 0.35]), horiz)[0]
    assert d_under > 3.0
    # At tabletop height z=0.75, ray hits the tabletop edge at x=-9.15
    d_top = raycast_facility(np.array([-9.4, 5.4, 0.75]), horiz)[0]
    assert d_top == pytest.approx(0.25, abs=0.02)


def test_transform_points_merges_front_and_rear_into_base_frame():
    class Vec:
        def __init__(self, x=0.0, y=0.0, z=0.0):
            self.x, self.y, self.z = x, y, z

    class Quat:
        def __init__(self, x=0.0, y=0.0, z=0.0, w=1.0):
            self.x, self.y, self.z, self.w = x, y, z, w

    class Tf:
        def __init__(self, xyz, yaw):
            self.translation = Vec(*xyz)
            self.rotation = Quat(0.0, 0.0, math.sin(yaw / 2), math.cos(yaw / 2))

    front_tf = Tf((0.30, 0.0, 0.15), 0.0)
    rear_tf = Tf((-0.30, 0.0, 0.15), math.pi)
    front_pts = np.array([[1.0, 0.0, 0.0]])
    rear_pts = np.array([[1.0, 0.0, 0.0]])
    merged = np.vstack((transform_points(front_pts, front_tf), transform_points(rear_pts, rear_tf)))
    assert merged == pytest.approx(np.array([[1.30, 0.0, 0.15], [-1.30, 0.0, 0.15]]), abs=1e-6)


def test_measure_facility_widths_detects_stations():
    angles = np.linspace(-np.pi, np.pi, 180, endpoint=False)
    elev = np.tan(np.deg2rad(np.linspace(-10, 20, 8)))
    h = np.column_stack((np.cos(angles), np.sin(angles), np.zeros_like(angles)))
    rays = np.repeat(h, len(elev), axis=0)
    rays[:, 2] = np.tile(elev, len(angles))
    rays /= np.linalg.norm(rays, axis=1, keepdims=True)

    clouds = []
    for s in np.linspace(0.0, PATROL_LENGTH_M, 150, endpoint=False):
        x, y, _ = patrol_pose(s)
        orig = np.array([x, y, 0.5])
        d = raycast_facility(orig, rays)
        valid = np.isfinite(d)
        clouds.append(orig + rays[valid] * d[valid, None])
    cloud = np.vstack(clouds)
    results = {name: measured for name, _, _, _, _, _, measured in measure_facility_widths(cloud)}
    assert results['central_spine'] == pytest.approx(3.78, abs=0.20)
    assert results['spine_protrusion'] == pytest.approx(3.44, abs=0.20)
    assert results['south_pinch'] == pytest.approx(3.41, abs=0.20)
    assert results['south_corridor'] == pytest.approx(2.96, abs=0.20)
