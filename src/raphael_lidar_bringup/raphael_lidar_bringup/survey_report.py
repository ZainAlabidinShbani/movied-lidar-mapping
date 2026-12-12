"""Measure corridor/facility widths from mapped points and archive survey snapshots."""

import csv
from datetime import datetime, timezone
import json
from math import atan2
from pathlib import Path
from tempfile import TemporaryDirectory
import time
from uuid import uuid4

import numpy as np
from geometry_msgs.msg import Point
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Empty
from std_srvs.srv import Trigger
from visualization_msgs.msg import Marker, MarkerArray

from .corridor import STATIONS
from .facility_map import FACILITY_STATIONS
from .node_runner import count_demo_simulators, run


def wall_position(points, axis=1):
    """Find the closest wall band along the cross axis with sufficient support."""
    if not len(points):
        return None
    along = 1 - axis
    ordered = points[np.argsort(np.abs(points[:, axis]))]
    split = np.flatnonzero(np.diff(np.abs(ordered[:, axis])) > 0.10) + 1
    for band in np.split(ordered, split):
        if len(band) >= 10 and np.ptp(band[:, along]) >= 0.12:
            # Clear width ends at the nearest face. A protrusion's underside or a
            # shelf joins the wall behind it into one band, so the band median would
            # land between the obstacle and the wall. A low quantile ignores stray points.
            near = np.quantile(np.abs(band[:, axis]), 0.05)
            return float(np.copysign(near, np.median(band[:, axis])))
    return None


def measure_widths(points):
    height_slice = points[(points[:, 2] >= 0.35) & (points[:, 2] <= 1.25)]
    for station, x, expected in STATIONS:
        slab = height_slice[np.abs(height_slice[:, 0] - x) <= 0.20]
        right = wall_position(slab[slab[:, 1] < 0], axis=1)
        left = wall_position(slab[slab[:, 1] > 0], axis=1)
        yield station, x, expected, right, left


def measure_facility_widths(points):
    """Measure clear widths across key facility stations along X or Y corridors."""
    height_slice = points[(points[:, 2] >= 0.35) & (points[:, 2] <= 1.25)]
    for name, cx, cy, span_axis, expected in FACILITY_STATIONS:
        if span_axis == 'x':
            slab = height_slice[np.abs(height_slice[:, 1] - cy) <= 0.25]
            low = wall_position(slab[slab[:, 0] < cx] - np.array([cx, 0.0, 0.0]), axis=0)
            high = wall_position(slab[slab[:, 0] > cx] - np.array([cx, 0.0, 0.0]), axis=0)
            p0 = (cx + low, cy) if low is not None else None
            p1 = (cx + high, cy) if high is not None else None
            width = (high - low) if (low is not None and high is not None) else None
        else:
            slab = height_slice[np.abs(height_slice[:, 0] - cx) <= 0.25]
            low = wall_position(slab[slab[:, 1] < cy] - np.array([0.0, cy, 0.0]), axis=1)
            high = wall_position(slab[slab[:, 1] > cy] - np.array([0.0, cy, 0.0]), axis=1)
            p0 = (cx, cy + low) if low is not None else None
            p1 = (cx, cy + high) if high is not None else None
            width = (high - low) if (low is not None and high is not None) else None
        yield name, cx, cy, expected, p0, p1, width


def write_grid(path, grid):
    pixels = np.asarray(grid.data, dtype=np.int8).reshape(grid.info.height, grid.info.width)
    grayscale = np.where(pixels < 0, 205, np.where(pixels >= 65, 0, 254)).astype(np.uint8)
    with path.open('wb') as image:
        image.write(f'P5\n{grid.info.width} {grid.info.height}\n255\n'.encode('ascii'))
        image.write(grayscale[::-1].tobytes())
    origin = grid.info.origin.position
    q = grid.info.origin.orientation
    norm = q.x**2 + q.y**2 + q.z**2 + q.w**2
    yaw = atan2(2 * (q.w * q.z + q.x * q.y), norm - 2 * (q.y**2 + q.z**2))
    path.with_suffix('.yaml').write_text(
        f'image: {path.name}\nmode: trinary\nresolution: {grid.info.resolution:.8g}\n'
        f'origin: [{origin.x:.8g}, {origin.y:.8g}, {yaw:.12g}]\n'
        'negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n',
        encoding='utf-8',
    )


def write_cloud(path, points):
    with path.open('wb') as ply:
        ply.write((
            'ply\nformat binary_little_endian 1.0\n'
            f'element vertex {len(points)}\n'
            'property float x\nproperty float y\nproperty float z\nend_header\n'
        ).encode('ascii'))
        ply.write(points.astype('<f4').tobytes())


def write_snapshot(output, revision, base_frame, grid, coverage, points, trajectory, offline,
                   scene_mode='facility'):
    header = grid.header
    output.mkdir(parents=True, exist_ok=True)
    timestamp = datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%SZ')
    destination = output / f'{timestamp}-{uuid4().hex[:8]}'
    with TemporaryDirectory(prefix='.survey-', dir=output) as staging:
        snapshot = Path(staging) / 'snapshot'
        snapshot.mkdir()
        write_grid(snapshot / 'occupancy.pgm', grid)
        write_grid(snapshot / 'coverage_gaps.pgm', coverage)
        write_cloud(snapshot / 'cloud.ply', points)
        with (snapshot / 'trajectory.csv').open('w', newline='', encoding='utf-8') as file:
            writer = csv.writer(file)
            writer.writerow(('stamp_ns', 'frame', 'child_frame', 'x_m', 'y_m', 'z_m',
                             'qx', 'qy', 'qz', 'qw'))
            for stamp, pose in sorted(trajectory.items()):
                t, q = pose.translation, pose.rotation
                writer.writerow((stamp, header.frame_id, base_frame, t.x, t.y, t.z,
                                 q.x, q.y, q.z, q.w))
        if offline and scene_mode == 'corridor':
            with (snapshot / 'corridor_width.csv').open('w', newline='', encoding='utf-8') as file:
                writer = csv.writer(file)
                writer.writerow(('station', 'frame', 'x_m', 'expected_m', 'measured_m', 'error_m', 'status'))
                for station, x, expected, right, left in measure_widths(points):
                    if right is None or left is None:
                        writer.writerow((station, header.frame_id, x, expected, '', '',
                                         'insufficient_points'))
                    else:
                        measured = left - right
                        writer.writerow((station, header.frame_id, x, expected, f'{measured:.3f}',
                                         f'{measured - expected:+.3f}', 'measured'))
        elif offline:
            with (snapshot / 'facility_widths.csv').open('w', newline='', encoding='utf-8') as file:
                writer = csv.writer(file)
                writer.writerow(('station', 'frame', 'x_m', 'y_m', 'nominal_m', 'measured_m', 'status'))
                for station, cx, cy, expected, _, _, measured in measure_facility_widths(points):
                    if measured is None:
                        writer.writerow((station, header.frame_id, cx, cy, expected, '',
                                         'insufficient_points'))
                    else:
                        writer.writerow((station, header.frame_id, cx, cy, expected,
                                         f'{measured:.3f}', 'measured'))
        else:
            with (snapshot / 'corridor_width.csv').open('w', newline='', encoding='utf-8') as file:
                writer = csv.writer(file)
                writer.writerow(('station', 'frame', 'x_m', 'expected_m', 'measured_m', 'error_m', 'status'))
        (snapshot / 'snapshot.json').write_text(json.dumps({
            'map_revision': revision,
            'stamp_ns': header.stamp.sec * 10**9 + header.stamp.nanosec,
            'frame_id': header.frame_id,
            'base_frame': base_frame,
            'trajectory_pose_count': len(trajectory),
            'voxel_point_count': len(points),
        }, indent=2) + '\n', encoding='utf-8')
        # Publish one directory only after every artifact has been staged.
        snapshot.rename(destination)
    return destination


class SurveyReport(Node):
    def __init__(self):
        super().__init__('raphael_survey_report')
        self.offline = self.declare_parameter('offline_corridor', False).value
        self.scene_mode = self.declare_parameter('scene_mode', 'facility').value
        if self.offline:
            self.save_at = None
            self.save_client = self.create_client(Trigger, '/raphael/survey/save')
            latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
            self.create_subscription(PointCloud2, '/raphael/survey/cloud', self.on_cloud, latched)
            self.markers = self.create_publisher(MarkerArray, '/raphael/survey/width_markers', latched)
            self.create_subscription(Empty, '/raphael/survey/run_complete', self.on_complete, latched)
            self.create_timer(0.25, self.save_when_complete, clock=Clock(clock_type=ClockType.STEADY_TIME))

    def on_cloud(self, message):
        points = point_cloud2.read_points_numpy(message, field_names=('x', 'y', 'z'))
        header = message.header
        markers = [Marker(action=Marker.DELETEALL, header=header)]
        if self.scene_mode == 'corridor':
            for idx, (_, x, _, right, left) in enumerate(measure_widths(points)):
                if right is None or left is None:
                    continue
                self._append_width_marker(markers, header, idx, (x, right), (x, left),
                                          (x, 0.0), f'{left - right:.2f} m')
        else:
            for idx, (name, cx, cy, _, p0, p1, measured) in enumerate(measure_facility_widths(points)):
                if p0 is None or p1 is None or measured is None:
                    continue
                mid = (0.5 * (p0[0] + p1[0]), 0.5 * (p0[1] + p1[1]))
                label = f'{name.replace("_", " ").title()}: {measured:.2f} m'
                self._append_width_marker(markers, header, idx, p0, p1, mid, label)
        self.markers.publish(MarkerArray(markers=markers))

    @staticmethod
    def _append_width_marker(markers, header, idx, p0, p1, label_xy, text):
        line = Marker(header=header, ns='width', id=idx, type=Marker.LINE_LIST)
        line.pose.orientation.w = 1.0
        line.scale.x = 0.05
        line.color.r = 0.25
        line.color.g = 0.90
        line.color.b = 1.0
        line.color.a = 0.95
        line.points = [Point(x=float(p0[0]), y=float(p0[1]), z=0.25),
                       Point(x=float(p1[0]), y=float(p1[1]), z=0.25)]
        label = Marker(header=header, ns='labels', id=idx, type=Marker.TEXT_VIEW_FACING)
        label.pose.orientation.w = 1.0
        label.pose.position = Point(x=float(label_xy[0]), y=float(label_xy[1]), z=0.65)
        label.scale.z = 0.24
        label.color.r = label.color.g = label.color.b = label.color.a = 1.0
        label.text = text
        markers.extend((line, label))

    def on_complete(self, _):
        # Allow the mapper to integrate the final messages after the completion event.
        self.save_at = time.monotonic() + 1.5

    def save_when_complete(self):
        if self.save_at is not None and time.monotonic() >= self.save_at:
            if not self.save_client.service_is_ready():
                return
            self.save_at = None
            if count_demo_simulators(self) > 1:
                # The completion event may come from another demo on this domain.
                self.get_logger().error(
                    'Not saving: more than one Raphael demo simulator is running on this ROS domain')
                return
            self.save_client.call_async(Trigger.Request()).add_done_callback(self.on_saved)

    def on_saved(self, future):
        response = future.result()
        if not response.success:
            self.get_logger().error(f'Survey export failed: {response.message}')


def main():
    run(SurveyReport)
