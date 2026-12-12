#!/usr/bin/env python3
"""Estimate the front LiDAR mount (height, roll, pitch) from the floor plane.

Read-only tool: it subscribes to one cloud topic (and optionally one IMU),
fits the floor with RANSAC and prints a YAML snippet for the `live` profile
of config/extrinsics.yaml. It never edits files and never publishes.

Park the robot on a flat floor with free floor around it, then run:
    ros2 run raphael_lidar_bringup estimate_lidar_mount.py
"""

import argparse
import math
import sys
import time

import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu, PointCloud2

from raphael_lidar_bringup.cloud_utils import cloud_xyz
from raphael_lidar_bringup.mount_estimation import (
    choose_floor, gravity_up, mount_from_floor, prepare_points,
    ransac_horizontal_planes, yaml_snippet)
from raphael_lidar_bringup.topics import FRONT_CLOUD


def main():
    parser = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    parser.add_argument('--topic', default=FRONT_CLOUD)
    parser.add_argument('--imu-topic', default='/raphael/livox/imu_192_168_24_57',
                        help="Cross-check against gravity ('' to skip)")
    parser.add_argument('--clouds', type=int, default=20)
    parser.add_argument('--timeout', type=float, default=30.0)
    parser.add_argument('--max-range', type=float, default=8.0)
    parser.add_argument('--threshold', type=float, default=0.03, help='RANSAC inlier distance, m')
    parser.add_argument('--max-tilt', type=float, default=35.0,
                        help='Accept planes within this angle of the sensor z axis, degrees')
    args = parser.parse_args(rclpy.utilities.remove_ros_args(sys.argv)[1:])

    rclpy.init()
    node = rclpy.create_node('raphael_estimate_lidar_mount')
    clouds, accels, frames = [], [], set()

    def on_cloud(msg):
        if len(clouds) < args.clouds:
            frames.add(msg.header.frame_id)
            clouds.append(cloud_xyz(msg))

    def on_imu(msg):
        a = msg.linear_acceleration
        accels.append((a.x, a.y, a.z))

    node.create_subscription(PointCloud2, args.topic, on_cloud, qos_profile_sensor_data)
    if args.imu_topic:
        node.create_subscription(Imu, args.imu_topic, on_imu, qos_profile_sensor_data)
    deadline = time.monotonic() + args.timeout
    try:
        while len(clouds) < args.clouds and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.2)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()

    if not clouds:
        print(f'No clouds received on {args.topic} within {args.timeout:.0f} s', file=sys.stderr)
        return 1
    points = prepare_points(clouds, max_range=args.max_range)
    print(f'Collected {len(clouds)} clouds from {args.topic} (frame {", ".join(sorted(frames))}), '
          f'{len(points)} points used')
    planes = ransac_horizontal_planes(points, max_tilt_deg=args.max_tilt,
                                      threshold=args.threshold)
    if not planes:
        print('No near-horizontal plane found. Is there free floor around the robot?',
              file=sys.stderr)
        return 2
    for index, plane in enumerate(planes):
        print(f'  plane {index}: distance {plane.distance:.3f} m, {plane.inliers} inliers, '
              f'rms {plane.rms * 1000:.1f} mm, up (sensor frame) '
              f'[{plane.normal[0]:+.3f} {plane.normal[1]:+.3f} {plane.normal[2]:+.3f}]')
    floor = choose_floor(planes)
    mount = mount_from_floor(floor)
    print(f'\nFloor = plane {planes.index(floor)}')
    print(f'  LiDAR height above floor: {mount.height:.3f} m')
    print(f'  roll  {math.degrees(mount.roll):+7.2f} deg   pitch {math.degrees(mount.pitch):+6.2f} deg')
    print(f'  upside down: {"YES (sensor z points down)" if mount.upside_down else "no"}')
    if mount.upside_down:
        print(f'  roll after removing the inversion: {math.degrees(mount.roll_residual):+.2f} deg')
    if accels:
        up, norm = gravity_up(accels)
        angle = math.degrees(math.acos(max(-1.0, min(1.0, float(up @ floor.normal)))))
        print(f'\nIMU {args.imu_topic}: {len(accels)} samples, |a| = {norm:.3f} '
              f'(raw units), up = [{up[0]:+.3f} {up[1]:+.3f} {up[2]:+.3f}]')
        print(f'  angle between IMU up and floor normal: {angle:.1f} deg'
              + ('  (IMU axes differ from the cloud frame)' if angle > 10 else ''))
    print('\n# Paste into config/extrinsics.yaml (x, y, yaw from the tape measurement).')
    print('# Height assumes raphael_base_link is at floor level, as in the CAD model.')
    print(yaml_snippet(mount))
    return 0


if __name__ == '__main__':
    sys.exit(main())
