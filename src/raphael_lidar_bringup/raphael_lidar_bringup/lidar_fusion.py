"""Fuse front and rear LiDAR clouds into a single unified 360-degree view.

By default each cloud is transformed into base_frame. With shared_frame:=true
both clouds must already be expressed in one common frame (the live robot's
driver publishes front and rear in raphael_livox_rf_laser); they are then
concatenated unchanged and the output keeps that frame.

self_filter:=true removes points inside an axis-aligned box in base_frame
(self_filter_min .. self_filter_max): the robot's own body and sensor brackets.
It needs base-frame mode, because the box is defined around the base.
"""

import math
import time

import numpy as np
from rclpy.clock import Clock, ClockType
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan, PointCloud2, PointField
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Header
from tf2_ros import Buffer, TransformException, TransformListener

from .cloud_utils import cloud_xyz, outside_box
from .safety import DisplayOnlyNode
from .topics import FRONT_CLOUD, REAR_CLOUD, UNIFIED_CLOUD, UNIFIED_SCAN
from .node_runner import run


def transform_points(points, transform):
    """Apply a geometry_msgs/Transform to an (N, 3) array."""
    if not len(points):
        return points
    q = transform.rotation
    axis = np.array([q.x, q.y, q.z], dtype=np.float64)
    cross = 2.0 * np.cross(axis, points)
    t = transform.translation
    offset = np.array([t.x, t.y, t.z], dtype=np.float64)
    return points + q.w * cross + np.cross(axis, cross) + offset


class LidarFusion(DisplayOnlyNode):
    def __init__(self):
        super().__init__('raphael_lidar_fusion')
        self.base_frame = self.declare_parameter('base_frame', 'base_link').value
        front_topic = self.declare_parameter('front_cloud_topic', FRONT_CLOUD).value
        rear_topic = self.declare_parameter('rear_cloud_topic', REAR_CLOUD).value
        cloud_out = self.declare_parameter('output_cloud_topic', UNIFIED_CLOUD).value
        scan_out = self.declare_parameter('output_scan_topic', UNIFIED_SCAN).value
        self.min_height = float(self.declare_parameter('min_height', 0.10).value)
        self.max_height = float(self.declare_parameter('max_height', 1.50).value)
        self.range_min = float(self.declare_parameter('range_min', 0.35).value)
        self.range_max = float(self.declare_parameter('range_max', 40.0).value)
        self.bins = int(self.declare_parameter('scan_bins', 720).value)
        self.shared_frame = bool(self.declare_parameter('shared_frame', False).value)
        self.output_frame = self.base_frame
        self.self_filter = bool(self.declare_parameter('self_filter', False).value)
        self.box_min = list(self.declare_parameter('self_filter_min', [-0.36, -0.30, -0.10]).value)
        self.box_max = list(self.declare_parameter('self_filter_max', [0.36, 0.30, 0.45]).value)
        outside_box(np.zeros((0, 3)), self.box_min, self.box_max)  # validate early
        if self.self_filter and self.shared_frame:
            self.get_logger().error('self_filter needs base-frame mode; ignoring it with shared_frame')
            self.self_filter = False

        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)
        self.sync_tolerance_ns = round(
            float(self.declare_parameter('sync_tolerance_s', 0.06).value) * 1e9)
        self.partner_wait_s = float(self.declare_parameter('partner_wait_s', 0.15).value)
        self.clouds = {}
        self.last_published_ns = -1

        self.cloud_pub = self.create_publisher(PointCloud2, cloud_out, qos_profile_sensor_data)
        self.scan_pub = self.create_publisher(LaserScan, scan_out, qos_profile_sensor_data)

        self.create_subscription(PointCloud2, front_topic,
                                 lambda msg: self.on_cloud('front', msg), qos_profile_sensor_data)
        self.create_subscription(PointCloud2, rear_topic,
                                 lambda msg: self.on_cloud('rear', msg), qos_profile_sensor_data)
        self.create_timer(0.05, self.publish_unified, clock=Clock(clock_type=ClockType.STEADY_TIME))

    def on_cloud(self, source, msg):
        if not msg.header.frame_id:
            return
        if self.shared_frame:
            self.on_shared_frame_cloud(source, msg)
            return
        try:
            transform = self.tf.lookup_transform(
                self.base_frame, msg.header.frame_id, Time.from_msg(msg.header.stamp))
        except TransformException:
            try:
                transform = self.tf.lookup_transform(self.base_frame, msg.header.frame_id, Time())
            except TransformException:
                return

        pts = returns_only(cloud_xyz(msg))
        if not len(pts):
            return
        pts = transform_points(pts, transform.transform)
        if self.self_filter:
            pts = pts[outside_box(pts, self.box_min, self.box_max)]
        self.store(source, msg, pts)

    def on_shared_frame_cloud(self, source, msg):
        frame = msg.header.frame_id
        if self.output_frame != frame:
            if any(entry[4] != frame for entry in self.clouds.values()):
                self.get_logger().warning(
                    f'shared_frame: {source} cloud is in {frame!r}, the other in '
                    f'{self.output_frame!r}; dropping it', throttle_duration_sec=5.0)
                return
            self.output_frame = frame
        pts = returns_only(cloud_xyz(msg))
        if len(pts):
            self.store(source, msg, pts)

    def store(self, source, msg, points):
        stamp_ns = Time.from_msg(msg.header.stamp).nanoseconds
        self.clouds[source] = (time.monotonic(), msg.header.stamp, points, stamp_ns,
                               msg.header.frame_id)
        self.publish_unified()

    def publish_unified(self):
        # Merge only clouds captured at the same instant. Merging a new front scan
        # with the previous rear scan places the rear points one frame off, which
        # shows up in RViz as doubled, shimmering walls while the robot moves.
        now_mono = time.monotonic()
        active = [entry for entry in self.clouds.values() if now_mono - entry[0] <= 2.0]
        if not active:
            return
        newest = max(active, key=lambda item: item[3])
        if newest[3] <= self.last_published_ns:
            return
        group = [item for item in active if abs(item[3] - newest[3]) <= self.sync_tolerance_ns]
        if len(group) < len(active) and now_mono - newest[0] < self.partner_wait_s:
            return  # The other sensor's matching scan is probably still on its way.
        self.last_published_ns = newest[3]
        stamp = newest[1]
        merged = np.vstack([item[2] for item in group])
        header = Header(stamp=stamp, frame_id=self.output_frame)

        if self.cloud_pub.get_subscription_count():
            intensity = np.clip(merged[:, 2], 0.0, 3.0).astype(np.float32)
            packed = np.column_stack((merged.astype(np.float32), intensity))
            fields = [
                PointField(name=name, offset=4 * idx, datatype=PointField.FLOAT32, count=1)
                for idx, name in enumerate(('x', 'y', 'z', 'intensity'))
            ]
            self.cloud_pub.publish(point_cloud2.create_cloud(header, fields, packed))

        if self.scan_pub.get_subscription_count():
            self.scan_pub.publish(self._to_laserscan(header, merged))

    def _to_laserscan(self, header, points):
        angle_min = -math.pi
        angle_max = math.pi
        angle_inc = (angle_max - angle_min) / self.bins
        ranges = np.full(self.bins, np.inf, dtype=np.float32)

        in_band = (points[:, 2] >= self.min_height) & (points[:, 2] <= self.max_height)
        band = points[in_band]
        if len(band):
            dist = np.hypot(band[:, 0], band[:, 1])
            valid = (dist >= self.range_min) & (dist <= self.range_max)
            if valid.any():
                band = band[valid]
                dist = dist[valid]
                angles = np.arctan2(band[:, 1], band[:, 0])
                idx = np.floor((angles - angle_min) / angle_inc).astype(np.int32)
                idx = np.clip(idx, 0, self.bins - 1)
                np.minimum.at(ranges, idx, dist.astype(np.float32))

        scan = LaserScan(header=header)
        scan.angle_min = angle_min
        scan.angle_max = angle_max
        scan.angle_increment = angle_inc
        scan.time_increment = 0.0
        scan.scan_time = 0.1
        scan.range_min = self.range_min
        scan.range_max = self.range_max
        scan.ranges = ranges.tolist()
        return scan


def returns_only(points):
    """Drop the (0, 0, 0) points Livox emits for directions with no return."""
    return points[np.any(points != 0.0, axis=1)]


def main():
    run(LidarFusion)
