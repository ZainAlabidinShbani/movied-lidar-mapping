"""Find where a heading offset between the real robot and the twin comes from.

Read-only: it subscribes to /raphael/odom and the fused scan, publishes
nothing. Drive the robot by hand while it records: straight ahead for about
2 m, then turn on the spot about 90 degrees, then straight again.

It compares three things the robot and its LiDAR must agree on:

1. odometry: while driving straight, the direction of travel must equal the
   heading odometry reports (a differential drive cannot move sideways). A
   steady difference means the robot's own heading (IMU or gyro yaw) is off.
2. LiDAR mount yaw: scan matching between scans taken before and after a
   straight stretch gives the motion as the LiDAR sees it, in the robot frame
   (through the current mount). The angle between that and straight ahead is
   the error of the mount yaw in config/extrinsics.yaml.
3. turn scale: during a turn, scan matching gives the true rotation. The
   ratio odometry / LiDAR is the robot's yaw scale (1.0 is correct).
4. LiDAR mount position: while the robot turns on the spot, the LiDAR moves
   on a circle around the robot's centre. A 2D hand-eye calibration over all
   motions (odometry A, scan matching B: A·X = X·B) gives the full mount
   correction X, so the tool prints the measured x, y and yaw.

Scan matching is a 2D point-to-point ICP on the fused scan, with the
odometry motion as the starting guess.
"""

import argparse
import math
import time

import numpy as np
from scipy.spatial import cKDTree


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def scan_points(ranges, angle_min, angle_increment, range_max=12.0):
    ranges = np.asarray(ranges, dtype=float)
    angles = angle_min + np.arange(len(ranges)) * angle_increment
    ok = np.isfinite(ranges) & (ranges > 0.3) & (ranges < range_max)
    return np.column_stack([ranges[ok] * np.cos(angles[ok]), ranges[ok] * np.sin(angles[ok])])


def icp_2d(source, target, guess=(0.0, 0.0, 0.0), iterations=40, max_pair=0.5):
    """Pose (x, y, yaw) of the source frame in the target frame: target ≈ R·source + t."""
    x, y, a = guess
    tree = cKDTree(target)
    gate = max_pair
    for _ in range(iterations):
        c, s = math.cos(a), math.sin(a)
        moved = source @ np.array([[c, -s], [s, c]]).T + [x, y]
        distance, index = tree.query(moved)
        keep = distance < gate
        if keep.sum() < 30:
            return None
        p, q = source[keep], target[index[keep]]
        pm, qm = p.mean(axis=0), q.mean(axis=0)
        h = (p - pm).T @ (q - qm)
        a = math.atan2(h[0, 1] - h[1, 0], h[0, 0] + h[1, 1])
        c, s = math.cos(a), math.sin(a)
        x, y = qm - np.array([[c, -s], [s, c]]) @ pm
        gate = max(0.08, gate * 0.8)
    c, s = math.cos(a), math.sin(a)
    moved = source @ np.array([[c, -s], [s, c]]).T + [x, y]
    distance, _ = tree.query(moved)
    return float(x), float(y), float(a), float(np.mean(distance < 0.08))


def relative(pose_a, pose_b):
    """Pose b in the frame of pose a: (dx, dy, dyaw)."""
    xa, ya, ta = pose_a
    xb, yb, tb = pose_b
    c, s = math.cos(-ta), math.sin(-ta)
    dx, dy = xb - xa, yb - ya
    return c * dx - s * dy, s * dx + c * dy, math.remainder(tb - ta, math.tau)


def analyse(odom, scans):
    """odom: [(t, x, y, yaw)], scans: [(t, points)]; returns a dict of findings."""
    odom = np.asarray(odom, dtype=float)
    if len(odom) < 10 or len(scans) < 10:
        return {'error': 'not enough data: is the robot publishing /raphael/odom and is fusion running?'}

    def pose_at(t):
        i = int(np.clip(np.searchsorted(odom[:, 0], t), 1, len(odom) - 1))
        return tuple(odom[i, 1:4])

    travel, mount, turns = [], [], []
    # 1 + 2: straight stretches, 0.5-1.5 m apart, odometry turned < 2 degrees.
    i = 0
    while i < len(scans):
        t0, p0 = scans[i]
        start = pose_at(t0)
        for j in range(i + 1, len(scans)):
            t1, p1 = scans[j]
            dx, dy, dyaw = relative(start, pose_at(t1))
            if abs(dyaw) > math.radians(2):
                break
            if math.hypot(dx, dy) >= 0.5:
                odom_xy = np.array(pose_at(t1)[:2]) - np.array(start[:2])
                heading = start[2] + dyaw / 2
                off = math.degrees(math.remainder(math.atan2(odom_xy[1], odom_xy[0]) - heading,
                                                  math.tau))
                if abs(off) > 90:            # reversing
                    off = math.degrees(math.remainder(math.radians(off) + math.pi, math.tau))
                travel.append(off)
                match = icp_2d(p1, p0, (dx, dy, dyaw))
                if match and match[3] > 0.5 and math.hypot(match[0], match[1]) > 0.3:
                    seen = math.degrees(math.atan2(match[1], match[0]))
                    if abs(seen) > 90:
                        seen = math.degrees(math.remainder(math.radians(seen) + math.pi, math.tau))
                    mount.append(seen)
                i = j
                break
        i += 1
    # 3: turns on the spot of 30-120 degrees.
    i = 0
    while i < len(scans):
        t0, p0 = scans[i]
        start = pose_at(t0)
        for j in range(i + 1, len(scans)):
            t1, p1 = scans[j]
            dx, dy, dyaw = relative(start, pose_at(t1))
            if math.hypot(dx, dy) > 0.25:
                break
            if abs(dyaw) >= math.radians(30):
                match = icp_2d(p1, p0, (dx, dy, dyaw))
                if match and match[3] > 0.5 and abs(match[2]) > math.radians(10):
                    turns.append(dyaw / match[2])
                i = j
                break
        i += 1

    # 4: hand-eye over many motions (turns fix the position).
    pairs = []
    for i in range(0, len(scans) - 5, 5):
        for j in (i + 5, i + 10, i + 15):
            if j >= len(scans):
                break
            a = relative(pose_at(scans[i][0]), pose_at(scans[j][0]))
            if math.hypot(a[0], a[1]) < 0.05 and abs(a[2]) < math.radians(5):
                continue
            match = icp_2d(scans[j][1], scans[i][1], a)
            if match and match[3] > 0.6:
                pairs.append((a, match[:3]))

    def stats(values):
        values = np.asarray(values, dtype=float)
        return None if not len(values) else {
            'n': int(len(values)), 'median': float(np.median(values)),
            'p10': float(np.percentile(values, 10)), 'p90': float(np.percentile(values, 90))}

    result = {'odom_travel_minus_heading_deg': stats(travel),
              'lidar_motion_direction_deg': stats(mount),
              'odom_over_lidar_turn_ratio': stats(turns)}
    if mount and sum(abs(a[2]) > math.radians(15) for a, _ in pairs) >= 5:
        result['mount_correction'] = hand_eye(pairs, math.radians(-np.median(mount)))
    return result


def hand_eye(pairs, yaw):
    """Correction X = (x, y, yaw) of the true robot frame from the assumed one.

    Solves (R_A - I)·t = R_X·t_B - t_A in least squares with robust
    reweighting; yaw (the rotation of X) comes from the straight stretches.
    """
    def rot(angle):
        return np.array([[math.cos(angle), -math.sin(angle)], [math.sin(angle), math.cos(angle)]])
    m = np.vstack([rot(a[2]) - np.eye(2) for a, _ in pairs])
    v = np.concatenate([rot(yaw) @ b[:2] - np.array(a[:2]) for a, b in pairs])
    weight = np.ones(len(v))
    for _ in range(5):
        t, *_ = np.linalg.lstsq(m * weight[:, None], v * weight, rcond=None)
        weight = 1.0 / np.maximum(np.abs(m @ t - v), 0.02)
    return float(t[0]), float(t[1]), float(yaw)


def corrected_mount(xy, yaw, correction):
    """Mount x, y, yaw after applying the hand-eye correction to the current mount."""
    cx, cy, cyaw = correction
    c, s = math.cos(cyaw), math.sin(cyaw)
    return (c * xy[0] - s * xy[1] + cx, s * xy[0] + c * xy[1] + cy,
            math.remainder(yaw + cyaw, math.tau))


def verdict(result, tolerance_deg=3.0, mount=None):
    current = mount
    lines = []
    travel = result.get('odom_travel_minus_heading_deg')
    mount = result.get('lidar_motion_direction_deg')
    correction = result.get('mount_correction')
    turns = result.get('odom_over_lidar_turn_ratio')
    if travel:
        if abs(travel['median']) > tolerance_deg:
            lines.append(f'ODOMETRY: the robot travels {travel["median"]:+.1f} deg away from the '
                         'heading it reports. Its own heading (IMU/gyro yaw) is offset: fix it on '
                         'the robot; the twin draws what the robot reports.')
        else:
            lines.append(f'odometry heading matches travel ({travel["median"]:+.1f} deg).')
    else:
        lines.append('no straight stretch found: drive straight ahead for 2 m.')
    if mount:
        if abs(mount['median']) > tolerance_deg:
            lines.append(f'LIDAR MOUNT: the LiDAR sees straight-ahead motion at '
                         f'{mount["median"]:+.1f} deg. Add {-mount["median"]:+.1f} deg '
                         f'({math.radians(-mount["median"]):+.4f} rad) to the yaw in '
                         'config/extrinsics.yaml (live.lidar.rpy[2]).')
        else:
            lines.append(f'LiDAR mount yaw is right ({mount["median"]:+.1f} deg).')
    if mount and correction and current and (
            abs(mount['median']) > tolerance_deg or math.hypot(*correction[:2]) > 0.03):
        x, y, yaw = corrected_mount(current[0], current[1], correction)
        lines.append(f'MEASURED MOUNT: put xyz [{x:.3f}, {y:.3f}, <z unchanged>] and yaw '
                     f'{yaw:.4f} rad ({math.degrees(yaw):.1f} deg) in live.lidar of '
                     'config/extrinsics.yaml (rpy[2]).')
    if turns:
        if abs(turns['median'] - 1.0) > 0.05:
            lines.append(f'TURN SCALE: odometry reports {turns["median"]:.2f}x the real rotation. '
                         'The heading drifts on every turn: the robot\'s gyro or wheel-base '
                         'calibration is off; fix it on the robot.')
        else:
            lines.append(f'turn scale is right ({turns["median"]:.2f}).')
    else:
        lines.append('no turn on the spot found: turn about 90 deg without driving.')
    return lines


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    parser.add_argument('--seconds', type=float, default=60.0)
    parser.add_argument('--odom-topic', default='/raphael/odom')
    parser.add_argument('--scan-topic', default='/raphael/scan_unified')
    parser.add_argument('--save', default='', help='also save the recording (.npz)')
    args = parser.parse_args(argv)

    import rclpy
    from nav_msgs.msg import Odometry
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import LaserScan
    rclpy.init()
    node = rclpy.create_node('raphael_heading_check')   # subscriptions only
    odom, scans = [], []
    node.create_subscription(Odometry, args.odom_topic, lambda m: odom.append((
        m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, m.pose.pose.position.x,
        m.pose.pose.position.y, yaw_of(m.pose.pose.orientation))), qos_profile_sensor_data)
    node.create_subscription(LaserScan, args.scan_topic, lambda m: scans.append((
        m.header.stamp.sec + m.header.stamp.nanosec * 1e-9,
        scan_points(m.ranges, m.angle_min, m.angle_increment))), qos_profile_sensor_data)
    print(f'Recording {args.seconds:.0f} s. Drive: 2 m straight, turn ~90 deg on the spot, '
          '2 m straight.', flush=True)
    end = time.monotonic() + args.seconds
    try:
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.05)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()
    odom.sort()
    scans.sort(key=lambda item: item[0])
    if args.save:
        np.savez_compressed(args.save, odom=np.array(odom),
                            scan_t=np.array([t for t, _ in scans]),
                            scan_n=np.array([len(p) for _, p in scans]),
                            scan_xy=np.vstack([p for _, p in scans]) if scans else np.empty((0, 2)))
    result = analyse(odom, scans)
    if 'error' in result:
        print(result['error'])
        return 2
    for key, value in result.items():
        print(f'{key}: {value}')
    current = None
    try:
        from pathlib import Path
        from ament_index_python.packages import get_package_share_directory
        from .extrinsics import load_live_mount
        share = Path(get_package_share_directory('raphael_lidar_bringup'))
        _, _, xyz, rpy = load_live_mount(share / 'config' / 'extrinsics.yaml')
        current = ((xyz[0], xyz[1]), rpy[2])
    except Exception as error:  # noqa: BLE001 - advice only
        print(f'(current mount unknown: {error})')
    print('\n'.join(verdict(result, mount=current)))
    return 0
