"""Accumulate dual LiDAR scans and point clouds in a fixed TF frame."""

from array import array
from collections import deque
from functools import partial
from pathlib import Path
import time

import numpy as np
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import OccupancyGrid, Path as RosPath
from raphael_survey_interfaces.msg import SurveyScene
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan, PointCloud2, PointField
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Header
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformException, TransformListener

from .survey_report import write_snapshot
from .topics import FRONT_CLOUD, REAR_CLOUD
from .voxel_cloud import VoxelCloud
from .node_runner import run


class SurveyMapper(Node):
    def __init__(self):
        super().__init__('raphael_survey_mapper')
        self.frame = self.declare_parameter('fixed_frame', 'odom').value
        self.base = self.declare_parameter('base_frame', 'base_link').value
        self.offline = self.declare_parameter('offline_corridor', False).value
        self.scene_mode = self.declare_parameter('scene_mode', 'facility').value
        self.output = Path(self.declare_parameter('output_dir', '~/raphael_surveys').value).expanduser()
        extent = self.declare_parameter('extent_m', 60.0).value
        self.resolution = float(self.declare_parameter('grid_resolution', 0.05).value)
        if not 0.02 <= self.resolution <= 0.5:
            raise ValueError('grid_resolution must be between 0.02 and 0.5 metres')
        hits = self.declare_parameter('voxel_min_hits', 1).value
        window_s = self.declare_parameter('voxel_window_s', 5.0).value
        limit = int(self.declare_parameter('voxel_limit', 400_000).value)
        if limit < 1:
            raise ValueError('voxel_limit must be positive')
        self.voxels = VoxelCloud(0.08, limit, hits, window_s)
        if not 1.0 <= extent <= 200.0:
            raise ValueError('extent_m must be between 1 and 200 metres')
        self.size = round(extent / self.resolution)
        self.lower = -0.5 * self.size * self.resolution
        shape = (self.size, self.size)
        self.evidence = np.zeros(shape, dtype=np.int64)
        self.known = np.zeros(shape, dtype=bool)
        self.hit = np.zeros(shape, dtype=bool)
        self.coverage = np.zeros(shape, dtype=np.uint32)
        self.trajectory = {}
        self.revision = 0
        self.latest_stamp = 0
        self.pending = {}
        self.last_saved = {}
        self.dirty = set()
        self.published_scene = 0
        self.window = None  # (row0, col0, row1, col1): only ever grows
        self.last_cloud_publish = 0.0
        self.cloud_period_s = float(self.declare_parameter('cloud_publish_period_s', 2.0).value)

        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.grid_pub = self.create_publisher(OccupancyGrid, '/raphael/survey/occupancy', latched)
        self.states_pub = self.create_publisher(OccupancyGrid, '/raphael/survey/coverage_states', latched)
        self.cloud_pub = self.create_publisher(PointCloud2, '/raphael/survey/cloud', latched)
        self.heat_pub = self.create_publisher(PointCloud2, '/raphael/survey/coverage', latched)
        self.path_pub = self.create_publisher(RosPath, '/raphael/survey/path', latched)
        self.scene_pub = self.create_publisher(SurveyScene, '/raphael/survey/scene', latched)
        self.observation_pub = self.create_publisher(
            PointCloud2, '/raphael/survey/registered_observations', qos_profile_sensor_data)
        for sensor, cloud_topic in ((57, FRONT_CLOUD), (58, REAR_CLOUD)):
            self.subscribe(f'/raphael/scan_{sensor}', LaserScan, self.integrate_scan)
            self.subscribe(cloud_topic, PointCloud2, partial(self.integrate_cloud, sensor))
        self.create_service(Trigger, '/raphael/survey/save', self.save_request)
        # Drain the final messages even after the player stops publishing /clock.
        steady_clock = Clock(clock_type=ClockType.STEADY_TIME)
        self.create_timer(0.1, self.integrate_pending, clock=steady_clock)
        self.create_timer(1.0, self.publish_maps, clock=steady_clock)

    def subscribe(self, topic, msg_type, integrate):
        self.pending[topic] = (deque(maxlen=8), integrate)
        self.create_subscription(msg_type, topic, partial(self.queue, topic), qos_profile_sensor_data)

    def queue(self, topic, message):
        if not message.header.frame_id or not (message.header.stamp.sec or message.header.stamp.nanosec):
            self.get_logger().warning(f'{topic}: missing frame or timestamp', throttle_duration_sec=5.0)
            return
        messages, _ = self.pending[topic]
        messages.append((time.monotonic(), message))

    def integrate_pending(self):
        for topic, (messages, integrate) in self.pending.items():
            while messages:
                arrival, message = messages[0]
                stamp = Time.from_msg(message.header.stamp)
                if stamp.nanoseconds <= self.last_saved.get(topic, -1):
                    messages.popleft()
                    continue
                try:
                    transform = self.tf.lookup_transform(self.frame, message.header.frame_id, stamp)
                except TransformException as error:
                    if time.monotonic() - arrival < 0.6:
                        break
                    messages.popleft()
                    self.get_logger().warning(
                        f'{topic}: waiting for timestamped TF to {self.frame}: {error}',
                        throttle_duration_sec=5.0,
                    )
                    continue
                messages.popleft()
                try:
                    changed = integrate(message, transform.transform, stamp.nanoseconds)
                except (AssertionError, ValueError) as error:
                    self.get_logger().warning(f'{topic}: {error}', throttle_duration_sec=5.0)
                else:
                    if changed:
                        self.commit_observation(stamp)
                self.last_saved[topic] = stamp.nanoseconds

    def commit_observation(self, stamp):
        self.revision += 1
        self.latest_stamp = max(self.latest_stamp, stamp.nanoseconds)
        if self.voxels.min_hits > 1:
            self.dirty.add('cloud')
        if stamp.nanoseconds in self.trajectory:
            return
        try:
            pose = self.tf.lookup_transform(self.frame, self.base, stamp).transform
        except TransformException as error:
            self.get_logger().warning(
                f'Trajectory pose unavailable at {stamp.nanoseconds}: {error}',
                throttle_duration_sec=5.0)
        else:
            self.trajectory[stamp.nanoseconds] = pose
            # Keep trajectory bounded on multi-hour continuous runs while preserving recent samples.
            if len(self.trajectory) > 20_000:
                oldest = next(iter(self.trajectory))
                del self.trajectory[oldest]
            self.dirty.add('path')

    def map_header(self):
        return Header(stamp=Time(nanoseconds=self.latest_stamp).to_msg(), frame_id=self.frame)

    @staticmethod
    def transform(points, transform):
        rotation = transform.rotation
        axis = np.array([rotation.x, rotation.y, rotation.z])
        cross = 2.0 * np.cross(axis, points)
        translation = transform.translation
        offset = np.array([translation.x, translation.y, translation.z])
        return points + rotation.w * cross + np.cross(axis, cross) + offset

    def grid_indices(self, xy):
        indices = np.floor((xy - self.lower) / self.resolution).astype(np.int32)
        x, y = indices.T
        inside = (x >= 0) & (x < self.size) & (y >= 0) & (y < self.size)
        return y[inside] * self.size + x[inside]

    def integrate_scan(self, scan, transform, _stamp):
        ranges = np.asarray(scan.ranges, dtype=np.float64)
        valid = np.isfinite(ranges) & (ranges >= scan.range_min) & (ranges <= scan.range_max)
        if not valid.any():
            return False
        distance = ranges[valid]
        angles = scan.angle_min + np.flatnonzero(valid) * scan.angle_increment
        local = np.column_stack((distance * np.cos(angles), distance * np.sin(angles),
                                 np.zeros_like(distance)))
        endpoints = self.transform(local, transform)[:, :2]
        origin = np.array([transform.translation.x, transform.translation.y])
        occupied = np.unique(self.grid_indices(endpoints))
        # Empty angular bins in a projected Livox scan do not establish free space.
        steps = max(1, int(np.ceil(distance.max() / (0.5 * self.resolution))))
        fractions = np.arange(steps)[:, None, None] / steps
        samples = origin + (endpoints - origin) * fractions
        free = np.setdiff1d(self.grid_indices(samples.reshape(-1, 2)), occupied)
        if not (free.size or occupied.size):
            return False
        evidence = self.evidence.ravel()
        # Sum evidence so the result does not depend on front/rear callback ordering.
        evidence[free] -= 1
        evidence[occupied] += 3
        np.clip(evidence, -60, 180, out=evidence)
        self.known.ravel()[free] = True
        self.known.ravel()[occupied] = True
        self.hit.ravel()[occupied] = True
        self.dirty.add('grid')
        return True

    def integrate_cloud(self, sensor, cloud, transform, stamp):
        fields = point_cloud2.read_points(cloud, field_names=('x', 'y', 'z'))
        # Bound the cost of processing dense live clouds.
        stride = max(1, (len(fields) + 29999) // 30000)
        local = np.column_stack([fields[axis][::stride] for axis in ('x', 'y', 'z')])
        finite = np.isfinite(local).all(axis=1)
        points = self.transform(local[finite], transform)
        inside = ((points[:, :2] >= self.lower)
                  & (points[:, :2] < -self.lower)).all(axis=1)
        points = points[inside]
        if not len(points):
            return False
        if self.observation_pub.get_subscription_count():
            header = Header(stamp=Time(nanoseconds=stamp).to_msg(), frame_id=self.frame)
            self.observation_pub.publish(point_cloud2.create_cloud_xyz32(header, points))
        cells = np.unique(self.grid_indices(points[:, :2]))
        self.coverage.ravel()[cells] += 1
        if self.voxels.observe(points, stamp, sensor, max(self.latest_stamp, stamp)):
            self.dirty.add('cloud')
        if len(self.voxels.samples) >= self.voxels.limit:
            self.get_logger().warning(
                f'3D voxel limit of {self.voxels.limit} reached; new voxels are no longer added',
                once=True)
        self.dirty.add('coverage')
        return True

    def grid_window(self):
        # Grow the published window in 4 m blocks. A grid whose size and origin
        # change every second makes RViz rebuild the map texture each update,
        # which flickers. Growing in blocks resizes it only a handful of times.
        rows, cols = np.nonzero(self.known)
        block = max(1, round(4.0 / self.resolution))
        wanted = (rows.min() - 2, cols.min() - 2, rows.max() + 3, cols.max() + 3)
        if self.window is not None and (
                wanted[0] >= self.window[0] and wanted[1] >= self.window[1]
                and wanted[2] <= self.window[2] and wanted[3] <= self.window[3]):
            return self.window
        lo_r, lo_c, hi_r, hi_c = wanted
        if self.window is not None:
            lo_r, lo_c = min(lo_r, self.window[0]), min(lo_c, self.window[1])
            hi_r, hi_c = max(hi_r, self.window[2]), max(hi_c, self.window[3])
        self.window = (
            max(0, (lo_r // block) * block), max(0, (lo_c // block) * block),
            min(self.size, -(-hi_r // block) * block), min(self.size, -(-hi_c // block) * block),
        )
        return self.window

    def make_grids(self, header):
        row, col, row_end, col_end = self.grid_window()
        window = np.s_[row:row_end, col:col_end]
        known = self.known[window]
        grid = OccupancyGrid(header=header)
        grid.info.resolution = self.resolution
        grid.info.height, grid.info.width = known.shape
        grid.info.origin.position.x = self.lower + float(col) * self.resolution
        grid.info.origin.position.y = self.lower + float(row) * self.resolution
        grid.info.origin.orientation.w = 1.0
        occupancy = np.where(self.evidence[window] > 0, 100, 0)
        cells = np.where(known, occupancy, -1).astype(np.int8)
        grid.data = array('b', cells.tobytes())
        states = np.where(known, np.where(self.hit[window], 100, 0), -1)
        coverage = OccupancyGrid(
            header=header, info=grid.info, data=array('b', states.astype(np.int8).tobytes()))
        return grid, coverage

    def save_request(self, _request, response):
        try:
            # The mapper's default mutually exclusive callback group owns every map
            # update and this service. All values below belong to this committed state.
            if not self.known.any() or not self.coverage.any():
                raise ValueError('Waiting for occupancy, coverage and point cloud data')
            grid, coverage = self.make_grids(self.map_header())
            response.message = str(write_snapshot(
                self.output, self.revision, self.base, grid, coverage,
                self.voxels.points(self.latest_stamp), self.trajectory, self.offline,
                scene_mode=self.scene_mode))
            response.success = True
            self.get_logger().info(f'Saved survey to {response.message}')
        except (OSError, ValueError) as error:
            response.message = str(error)
        return response

    def _build_poses(self, items):
        poses = []
        for stamp, transform in items:
            pose = PoseStamped(header=Header(stamp=Time(nanoseconds=stamp).to_msg(),
                                             frame_id=self.frame))
            t = transform.translation
            pose.pose.position.x, pose.pose.position.y, pose.pose.position.z = t.x, t.y, t.z
            pose.pose.orientation = transform.rotation
            poses.append(pose)
        return poses

    def publish_maps(self):
        header = self.map_header()
        publish_scene = (self.revision != self.published_scene and self.scene_pub.get_subscription_count()
                         and self.known.any() and self.trajectory and self.coverage.any())
        publish_grid = 'grid' in self.dirty and self.known.any()
        if publish_grid or publish_scene:
            grid, coverage = self.make_grids(header)
        if publish_grid:
            self.grid_pub.publish(grid)
            self.states_pub.publish(coverage)
        # The full cloud holds ~260k points per lap. Republishing it every second
        # stalls RViz once a second, so it is throttled; it stays dirty until sent.
        now = time.monotonic()
        publish_cloud = 'cloud' in self.dirty and now - self.last_cloud_publish >= self.cloud_period_s
        if publish_cloud or publish_scene:
            cloud = self.voxels.points(self.latest_stamp)
            cloud_msg = point_cloud2.create_cloud_xyz32(header, cloud)
        if publish_cloud:
            self.cloud_pub.publish(cloud_msg)
            self.last_cloud_publish = now
        publish_path = 'path' in self.dirty and self.path_pub.get_subscription_count() and self.trajectory
        if publish_path or publish_scene:
            items = sorted(self.trajectory.items())
            if publish_path:
                stride = max(1, len(items) // 1500)
                self.path_pub.publish(RosPath(header=header, poses=self._build_poses(items[::stride])))
            if publish_scene:
                self.scene_pub.publish(SurveyScene(
                    header=header, map_revision=self.revision, occupancy=grid,
                    trajectory=RosPath(header=header, poses=self._build_poses(items)), cloud=cloud_msg))
                self.published_scene = self.revision
        if 'coverage' in self.dirty:
            rows, cols = np.nonzero(self.coverage)
            x = self.lower + (cols + 0.5) * self.resolution
            y = self.lower + (rows + 0.5) * self.resolution
            points = np.column_stack((x, y, np.full(x.shape, 0.02), self.coverage[rows, cols]))
            fields = [
                PointField(name=name, offset=4 * idx, datatype=PointField.FLOAT32, count=1)
                for idx, name in enumerate(('x', 'y', 'z', 'intensity'))
            ]
            self.heat_pub.publish(point_cloud2.create_cloud(header, fields, points))
        keep_cloud = 'cloud' in self.dirty and not publish_cloud
        self.dirty.clear()
        if keep_cloud:
            self.dirty.add('cloud')


def main():
    run(SurveyMapper)
