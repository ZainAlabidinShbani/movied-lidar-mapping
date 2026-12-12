"""Publish audit findings and dashboard telemetry from committed survey scenes."""

from collections import deque
from concurrent.futures import ThreadPoolExecutor
import json
from math import atan2, isfinite
from pathlib import Path
import time

from ament_index_python.packages import get_package_share_path
from geometry_msgs.msg import Point32, PoseStamped
from nav_msgs.msg import OccupancyGrid
import numpy as np
from raphael_survey_interfaces.msg import SurveyScene
import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import PointCloud, PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import String
from visualization_msgs.msg import Marker, MarkerArray

from .analysis import analyze
from .model import Grid, Scene, Settings, Standards
from .snapshot import write_findings


def stamp_ns(header):
    return header.stamp.sec * 10**9 + header.stamp.nanosec


def scene_data(message, observations):
    header = message.header
    revision_stamp = stamp_ns(header)
    if not header.frame_id or any(
        component.header != header for component in (message.occupancy, message.cloud,
                                                      message.trajectory)
    ):
        raise ValueError('Survey scene components must share one fixed frame and timestamp')
    if any(pose.header.frame_id != header.frame_id or stamp_ns(pose.header) > revision_stamp
           for pose in message.trajectory.poses):
        raise ValueError('Trajectory poses must belong to the scene frame and revision')
    info = message.occupancy.info
    q = info.origin.orientation
    yaw = atan2(2 * (q.w * q.z + q.x * q.y), q.w**2 + q.x**2 - q.y**2 - q.z**2)
    grid = Grid(np.asarray(message.occupancy.data, dtype=np.int16).reshape(info.height, info.width),
                info.resolution, (info.origin.position.x, info.origin.position.y, yaw))
    cloud = point_cloud2.read_points_numpy(message.cloud, field_names=('x', 'y', 'z'))
    route = [(pose.pose.position.x, pose.pose.position.y, pose.pose.position.z)
             for pose in message.trajectory.poses]
    frames = tuple((stamp, xyz) for frame, stamp, xyz in observations
                   if frame == header.frame_id and 0 <= revision_stamp - stamp <= 8_000_000_000)
    return Scene(cloud, np.asarray(route).reshape(-1, 3), grid, header.frame_id,
                 message.map_revision, revision_stamp, observations=frames)


def dashboard_finding(record, batch):
    return {
        **record,
        'finding_id': record['id'],
        'status': record['pass_fail'],
        'metric': record['category'],
        'value': record['measured_value'],
        'u95': record['uncertainty'] if record['confidence'] == 0.95 else None,
        'audit_batch': batch,
    }


def obstacle_markers(header, findings):
    markers = [Marker(header=header, action=Marker.DELETEALL)]
    for row in findings:
        details = row['details']
        if row['category'] not in ('obstacle_depth', 'protrusion_depth'):
            continue
        low, high = np.array(details['box_min']), np.array(details['box_max'])
        center = (low + high) / 2
        marker = Marker(header=header, ns='audit_intrusions', id=len(markers),
                        type=Marker.CUBE, action=Marker.ADD)
        marker.pose.position.x, marker.pose.position.y, marker.pose.position.z = map(float, center)
        marker.pose.orientation.w = 1.0
        marker.scale.x, marker.scale.y, marker.scale.z = map(float, np.maximum(high - low, 0.08))
        marker.color.r, marker.color.g, marker.color.a = 0.9, 0.35, 0.65
        markers.append(marker)
        if len(markers) == 256:
            break
    return MarkerArray(markers=markers)


def carry_step_evidence(result, previous):
    """Keep earlier temporal evidence only while the same step remains in the map."""
    same_run = (previous is not None and result['frame_id'] == previous['frame_id']
                and result['map_revision'] > previous['map_revision']
                and result['stamp_ns'] >= previous['stamp_ns'])
    verified = [row for row in previous['findings'] if row['category'] == 'step_rise'
                and row['confidence'] == 0.95] if same_run else []
    for row in result['findings']:
        if row['category'] != 'step_rise':
            continue
        if row['confidence'] == 0.95:
            row['details']['evidence_revision'] = result['map_revision']
            row['details']['evidence_stamp_ns'] = result['stamp_ns']
            continue
        for earlier in verified:
            separation = np.hypot(row['x'] - earlier['x'], row['y'] - earlier['y'])
            if (separation <= 0.20
                    and abs(row['details']['candidate_rise_mm'] - earlier['measured_value'])
                    <= max(earlier['uncertainty'], 6.0)):
                for key in ('measured_value', 'uncertainty', 'confidence', 'pass_fail', 'limit', 'reason'):
                    row[key] = earlier[key]
                row['details'] = {**earlier['details'], **row['details']}
                break


class AccessibilityAudit(Node):
    def __init__(self):
        super().__init__('accessibility_audit')
        share = get_package_share_path('raphael_accessibility_audit')
        path = self.declare_parameter('standards_file', str(share / 'config/standards_ada.yaml')).value
        self.standards = Standards(Path(path).expanduser())
        self.settings = Settings(
            interval_m=self.declare_parameter('interval_m', 0.5).value,
            step_interval_m=self.declare_parameter('step_interval_m', 0.10).value,
            min_step_mm=self.declare_parameter('min_step_mm', 5.0).value,
            step_error_floor_mm=self.declare_parameter('step_error_floor_mm', 5.0).value,
            base_height_m=self.declare_parameter('base_height_m', 0.0).value,
            surface_kind=self.declare_parameter('surface_kind', 'unknown').value,
        )
        self.output = Path(self.declare_parameter(
            'output_dir', '~/raphael_audit/live').value).expanduser()
        interval = self.declare_parameter('update_period_s', 2.0).value
        if not isfinite(interval) or interval <= 0:
            raise ValueError('update_period_s must be positive')
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(SurveyScene, '/raphael/survey/scene', self.on_scene, latched)
        self.create_subscription(PointCloud2, '/raphael/survey/registered_observations',
                                 self.on_observation, qos_profile_sensor_data)
        self.map = self.create_publisher(OccupancyGrid, '/raphael/ui/map', latched)
        self.pose = self.create_publisher(PoseStamped, '/raphael/ui/pose', latched)
        self.preview = self.create_publisher(PointCloud, '/raphael/ui/cloud_preview', latched)
        self.boxes = self.create_publisher(MarkerArray, '/raphael/ui/dynamic_boxes', latched)
        self.findings = self.create_publisher(String, '/raphael/ui/findings', 128)
        self.pending = None
        self.observations = deque(maxlen=64)
        self.last_result = None
        self.last_heartbeat = 0.0
        self.worker = ThreadPoolExecutor(max_workers=1)
        self.job = None
        self.create_timer(interval, self.update, clock=Clock(clock_type=ClockType.STEADY_TIME))

    def on_scene(self, msg):
        self.pending = msg

    def on_observation(self, msg):
        try:
            points = point_cloud2.read_points_numpy(msg, field_names=('x', 'y', 'z'))
        except (AssertionError, ValueError):
            return
        self.observations.append((msg.header.frame_id, stamp_ns(msg.header), points))

    def publish(self, message, scene, result):
        self.map.publish(message.occupancy)
        if message.trajectory.poses:
            self.pose.publish(message.trajectory.poses[-1])
        points = scene.cloud[np.isfinite(scene.cloud).all(axis=1)]
        stride = max(1, (len(points) + 4999) // 5000)
        preview = [Point32(x=float(x), y=float(y), z=float(z)) for x, y, z in points[::stride]]
        self.preview.publish(PointCloud(header=message.header, points=preview))
        self.boxes.publish(obstacle_markers(message.header, result['findings']))
        # Send higher-priority findings last so a late subscriber's bounded
        # browser list retains them. The files contain all measurements.
        priority = {'not_applicable': 0, 'pass': 1, 'unknown': 2, 'review': 3, 'fail': 4}
        batch = f'{scene.frame}/{scene.stamp_ns}/{scene.revision}'
        sorted_rows = sorted(result['findings'], key=lambda row: priority[row['pass_fail']])
        for record in sorted_rows[-100:]:
            payload = json.dumps(dashboard_finding(record, batch), allow_nan=False, separators=(',', ':'))
            self.findings.publish(String(data=payload))

    def update(self):
        if self.job is not None and self.job.done():
            try:
                message, scene, result, export_error = self.job.result()
            except (AssertionError, ValueError) as error:
                self.get_logger().error(f'Audit scene rejected: {error}')
            else:
                self.last_result = message, scene, result
                self.last_heartbeat = 0.0
                if export_error:
                    self.get_logger().error(f'Could not write findings: {export_error}')
            self.job = None
        if self.pending is not None and self.job is None:
            message, self.pending = self.pending, None
            previous = self.last_result[2] if self.last_result else None
            self.job = self.worker.submit(self.process, message, tuple(self.observations), previous)
        if self.last_result is not None and time.monotonic() - self.last_heartbeat >= 5:
            self.publish(*self.last_result)
            self.last_heartbeat = time.monotonic()

    def process(self, message, observations, previous):
        scene = scene_data(message, observations)
        result = analyze(scene, self.standards, self.settings)
        carry_step_evidence(result, previous)
        export_error = None
        try:
            write_findings(self.output, result)
        except (OSError, ValueError) as error:
            export_error = str(error)
        return message, scene, result, export_error

    def destroy_node(self):
        self.worker.shutdown(wait=True, cancel_futures=True)
        return super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    try:
        node = AccessibilityAudit()
        try:
            rclpy.spin(node)
        finally:
            node.destroy_node()
    except KeyboardInterrupt:
        pass
    finally:
        rclpy.try_shutdown()
