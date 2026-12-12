import math

import numpy as np
import pytest

from raphael_lidar_bringup.heading_check import analyse, corrected_mount, icp_2d, verdict


def _world():
    rng = np.random.default_rng(0)
    walls = []
    for x0, y0, x1, y1 in ((-4, -3, 8, -3), (8, -3, 8, 5), (8, 5, -4, 5), (-4, 5, -4, -3),
                           (2, 1, 3, 1), (3, 1, 3, 1.6), (-1, -1.5, -1, -0.5), (5, 3, 6.2, 3.4)):
        n = int(math.hypot(x1 - x0, y1 - y0) / 0.03)
        walls.append(np.column_stack([np.linspace(x0, x1, n), np.linspace(y0, y1, n)]))
    return np.vstack(walls) + rng.normal(0, 0.005, (sum(len(w) for w in walls), 2))


def _drive(mount_yaw=0.0, odom_offset=0.0, turn_scale=1.0, mount_xy=(0.0, 0.0)):
    """2 m straight, 90 deg turn on the spot, 2 m straight; 10 Hz scans."""
    poses = []
    for k in range(50):
        poses.append((0.04 * k, 0.0, 0.0))
    for k in range(1, 46):
        poses.append((2.0 - 0.04, 0.0, math.radians(2 * k)))
    for k in range(1, 50):
        poses.append((1.96, 0.04 * k, math.pi / 2))
    world, odom, scans = _world(), [], []
    for i, (x, y, yaw) in enumerate(poses):
        t = 0.1 * i
        odom.append((t, x, y, yaw * turn_scale + odom_offset))
        lx = x + math.cos(yaw) * mount_xy[0] - math.sin(yaw) * mount_xy[1]
        ly = y + math.sin(yaw) * mount_xy[0] + math.cos(yaw) * mount_xy[1]
        c, s = math.cos(-(yaw + mount_yaw)), math.sin(-(yaw + mount_yaw))
        local = (world - [lx, ly]) @ np.array([[c, -s], [s, c]]).T   # in the LiDAR frame
        scans.append((t, local[np.hypot(*local.T) < 10.0]))
    return odom, scans


def test_icp_recovers_a_known_motion():
    world = _world()
    c, s = math.cos(-0.1), math.sin(-0.1)
    moved = (world - [0.4, 0.1]) @ np.array([[c, -s], [s, c]]).T
    x, y, a, inliers = icp_2d(moved, world, (0.3, 0.0, 0.05))
    assert (x, y, a) == pytest.approx((0.4, 0.1, 0.1), abs=0.01) and inliers > 0.9


def test_a_correct_robot_passes_every_check():
    result = analyse(*_drive())
    assert abs(result['odom_travel_minus_heading_deg']['median']) < 1.0
    assert abs(result['lidar_motion_direction_deg']['median']) < 1.0
    assert result['odom_over_lidar_turn_ratio']['median'] == pytest.approx(1.0, abs=0.02)
    assert not any(line.isupper() or line.split(':')[0].isupper() for line in verdict(result))


def test_a_wrong_lidar_mount_yaw_is_measured_with_its_fix():
    result = analyse(*_drive(mount_yaw=math.radians(8)))
    assert result['lidar_motion_direction_deg']['median'] == pytest.approx(-8.0, abs=1.0)
    assert abs(result['odom_travel_minus_heading_deg']['median']) < 1.0
    assert any(line.startswith('LIDAR MOUNT') and '+8.' in line for line in verdict(result))


def test_an_offset_odometry_heading_is_blamed_on_the_robot():
    result = analyse(*_drive(odom_offset=math.radians(20)))
    assert result['odom_travel_minus_heading_deg']['median'] == pytest.approx(-20.0, abs=1.0)
    assert any(line.startswith('ODOMETRY') for line in verdict(result))


def test_a_wrong_turn_scale_is_measured():
    result = analyse(*_drive(turn_scale=0.9))
    assert result['odom_over_lidar_turn_ratio']['median'] == pytest.approx(0.9, abs=0.03)
    assert any(line.startswith('TURN SCALE') for line in verdict(result))


def test_the_full_mount_pose_is_measured_from_turns():
    # True LiDAR at the front-left corner, turned 40 deg; the config says (0, 0, 0).
    result = analyse(*_drive(mount_yaw=math.radians(40), mount_xy=(0.25, 0.15)))
    x, y, yaw = corrected_mount((0.0, 0.0), 0.0, result['mount_correction'])
    assert (x, y) == pytest.approx((0.25, 0.15), abs=0.02)
    assert math.degrees(yaw) == pytest.approx(40.0, abs=1.0)
    advice = [line for line in verdict(result, mount=((0.0, 0.0), 0.0))
              if line.startswith('MEASURED MOUNT')]
    assert advice and '0.25' in advice[0] and '40.' in advice[0]
