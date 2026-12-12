#!/usr/bin/env python3
"""Save a side-by-side PNG from the two Raphael LaserScan topics."""

import argparse
from pathlib import Path
import time

import numpy as np
import rclpy
from matplotlib.backends.backend_agg import FigureCanvasAgg
from matplotlib.figure import Figure
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan


TOPICS = ('/raphael/scan_57', '/raphael/scan_58')


def scan_points(scan):
    ranges = np.asarray(scan.ranges, dtype=float)
    angles = scan.angle_min + np.arange(ranges.size) * scan.angle_increment
    valid = np.isfinite(ranges) & (ranges >= scan.range_min) & (ranges <= scan.range_max)
    return ranges[valid] * np.cos(angles[valid]), ranges[valid] * np.sin(angles[valid])


def save_plot(scans, output, synthetic):
    points = {topic: scan_points(scan) for topic, scan in scans.items()}
    extent = max((np.hypot(x, y).max(initial=0.0) for x, y in points.values()), default=0.0)
    extent = max(1.0, extent * 1.08)
    fig = Figure(figsize=(10, 5.2), layout='constrained')
    FigureCanvasAgg(fig)
    axes = fig.subplots(1, 2)
    fig.suptitle('Raphael LiDAR scans' + (' — synthetic test data' if synthetic else ''))
    for ax, topic in zip(axes, TOPICS):
        ax.set_title(topic)
        ax.set(xlabel='Forward x (m)', ylabel='Left y (m)',
               xlim=(-extent, extent), ylim=(-extent, extent), aspect='equal')
        ax.set_axisbelow(True)
        ax.grid(alpha=0.25)
        if topic in scans:
            scan = scans[topic]
            x, y = points[topic]
            ax.scatter(x, y, s=12, color='#176b91')
            ax.scatter(0, 0, s=45, marker='+', color='#222222')
            ax.set_title(f'{topic}\n{scan.header.frame_id} · {len(x)} valid returns')
        else:
            ax.text(0.5, 0.5, 'No scan received', ha='center', va='center',
                    transform=ax.transAxes)
    fig.savefig(output, dpi=160)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output', type=Path, help='Path to the output PNG')
    parser.add_argument('--timeout', type=float, default=15.0, help='Seconds to wait for scans')
    parser.add_argument('--synthetic', action='store_true', help='Label isolated test data')
    args = parser.parse_args()

    scans = {}
    rclpy.init(args=[])
    node = rclpy.create_node('raphael_scan_png')
    try:
        for topic in TOPICS:
            node.create_subscription(
                LaserScan, topic, lambda scan, topic=topic: scans.setdefault(topic, scan),
                qos_profile_sensor_data,
            )
        deadline = time.monotonic() + args.timeout
        while len(scans) < len(TOPICS) and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()

    for topic in TOPICS:
        print(f'{topic}: {"received" if topic in scans else "timed out"}')
    if scans:
        save_plot(scans, args.output, args.synthetic)
        print(f'Saved {args.output.resolve()}')
    return 0 if len(scans) == len(TOPICS) else 1


if __name__ == '__main__':
    raise SystemExit(main())
