"""Remember and save the map the robot builds while it is driven around.

Runs with the live twin (mapping:=true) next to slam_toolbox, which turns the
fused scan into a drift-corrected 2D map and the TF map_frame -> raphael_odom.
This node adds the memory and the saving:

  - keeps the latest 2D map from slam_toolbox (map_topic)
  - accumulates the body-filtered 3D cloud in map_frame (VoxelMap) and the
    robot's path
  - saves everything to one session directory: every autosave_period_s, on
    the save service, and when the launch stops (Ctrl+C)
  - publishes the 3D map and the path for RViz
  - checks the clear width of passages, hallways and doorways in the 2D map
    (passages.py): red markers where narrower than passage_required_width
    (0.90 m), blue where measured and wide enough; saved as passages.csv and
    passages.png

Saving also asks slam_toolbox to serialize its pose graph into the session,
so a mapping run can be continued or used for localization later.

Display-only: it never publishes on robot command topics, and it never drives
the robot. Someone drives it (teleop) while the map grows.

Outputs: /raphael/twin/map_cloud (PointCloud2, latched), /raphael/twin/map_path
(nav_msgs/Path), /raphael/twin/passages (MarkerArray, latched), service
/raphael/twin/save_map (std_srvs/Trigger).
"""

import math
import time

from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import OccupancyGrid, Path as RosPath
import numpy as np
from rclpy.clock import Clock, ClockType
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from geometry_msgs.msg import Point
from std_msgs.msg import ColorRGBA, Header
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformException, TransformListener
from visualization_msgs.msg import Marker, MarkerArray

from .cloud_utils import cloud_xyz
from .lidar_fusion import transform_points
from .live_map import VoxelMap, new_session_dir, replace_file, save_map, yaw_of
from .passages import FAIL_RGB, OK_RGB, PassageParams, grid_passages, render_png, write_csv
from .node_runner import run
from .safety import DisplayOnlyNode
from .topics import UNIFIED_CLOUD


MAP_CLOUD_TOPIC = '/raphael/twin/map_cloud'
MAP_PATH_TOPIC = '/raphael/twin/map_path'
SAVE_SERVICE = '/raphael/twin/save_map'
PASSAGES_TOPIC = '/raphael/twin/passages'


def passage_markers(passages, frame, required_width):
    """Red (too narrow) / blue (ok) bar across each passage, its narrow stretch and width."""
    markers = MarkerArray()
    clear = Marker(action=Marker.DELETEALL)
    clear.header.frame_id = frame
    markers.markers.append(clear)
    for index, p in enumerate(passages):
        r, g, b = (c / 255.0 for c in (OK_RGB if p.ok else FAIL_RGB))
        colour = ColorRGBA(r=r, g=g, b=b, a=1.0)
        bar = Marker(ns='passage_width', id=index, type=Marker.LINE_LIST, action=Marker.ADD)
        bar.header.frame_id = frame
        bar.pose.orientation.w = 1.0
        bar.scale.x = 0.04 if p.ok else 0.08
        bar.points = [Point(x=float(x), y=float(y), z=0.06) for x, y in p.ends]
        bar.color = colour
        markers.markers.append(bar)
        if not p.ok and p.narrow is not None and len(p.narrow):
            stretch = Marker(ns='passage_too_narrow', id=index, type=Marker.CUBE_LIST,
                             action=Marker.ADD)
            stretch.header.frame_id = frame
            stretch.pose.orientation.w = 1.0
            stretch.scale.x = stretch.scale.y = 0.08
            stretch.scale.z = 0.02
            stretch.points = [Point(x=float(x), y=float(y), z=0.05) for x, y in p.narrow]
            stretch.color = ColorRGBA(r=r, g=g, b=b, a=0.8)
            markers.markers.append(stretch)
        label = Marker(ns='passage_label', id=index, type=Marker.TEXT_VIEW_FACING,
                       action=Marker.ADD)
        label.header.frame_id = frame
        label.pose.position = Point(x=float(p.center[0]), y=float(p.center[1]), z=0.5)
        label.pose.orientation.w = 1.0
        label.scale.z = 0.18 if p.ok else 0.26
        label.color = colour
        label.text = (f'{p.width:.2f} m' if p.ok
                      else f'{p.width:.2f} m < {required_width:.2f}')
        markers.markers.append(label)
    return markers


class TwinMapper(DisplayOnlyNode):
    def __init__(self, node_name='raphael_twin_mapper', **kwargs):
        super().__init__(node_name, **kwargs)
        param = lambda name, value: self.declare_parameter(name, value).value  # noqa: E731
        self.map_frame = param('map_frame', 'raphael_twin_map')
        self.base_frame = param('base_frame', 'raphael_base_link')
        self.output_root = param('output_dir', '~/raphael_maps')
        map_topic = param('map_topic', '/raphael/twin/map')
        input_topic = param('input_topic', UNIFIED_CLOUD)
        self.serialize_service = param('serialize_service',
                                       '/raphael/twin/slam_toolbox/serialize_map')
        self.integrate_period_s = float(param('integrate_period_s', 0.2))
        self.max_range = float(param('max_range', 15.0))
        self.min_z = float(param('min_z', -0.15))      # mirror points below a glossy floor
        self.max_z = float(param('max_z', 3.0))
        self.autosave_period_s = float(param('autosave_period_s', 10.0))
        # The pose graph grows to tens of MB and slam_toolbox pauses while it
        # writes it, so autosaves include it at most this often (manual: always).
        self.posegraph_period_s = float(param('posegraph_period_s', 60.0))
        self.last_posegraph = -math.inf
        self.cloud_period_s = float(param('cloud_publish_period_s', 3.0))
        # RViz only: floor points sit on the floor grid and the 2D map and
        # bury them. The saved cloud.ply keeps the floor.
        self.display_min_z = float(param('display_min_z', 0.10))
        # Clear width check. SLAM maps draw walls ~5 cm thick per side: on the
        # simulated facility widths read 0.10 m narrow, hence the correction.
        self.passage_params = PassageParams(
            required_width=float(param('passage_required_width', 0.90)),
            check_max=float(param('passage_check_max', 1.60)),
            width_correction=float(param('passage_width_correction', 0.10)))
        self.passage_period_s = float(param('passage_period_s', 5.0))
        self.passages = []
        self.checked_grid = None
        self.voxels = VoxelMap(float(param('voxel_size', 0.05)),
                               int(param('voxel_limit', 4_000_000)),
                               int(param('voxel_min_hits', 2)))

        self.session = None            # created on the first save
        self.grid = None
        self.trajectory = []           # (stamp_ns, x, y, z, qx, qy, qz, qw)
        self.last_integrated = 0.0
        self.changed_since_save = False
        self.cloud_dirty = False
        self.last_cloud_publish = 0.0

        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.cloud_pub = self.create_publisher(PointCloud2, MAP_CLOUD_TOPIC, latched)
        self.path_pub = self.create_publisher(RosPath, MAP_PATH_TOPIC, latched)
        self.passages_pub = self.create_publisher(MarkerArray, PASSAGES_TOPIC, latched)
        # Volatile + reliable matches slam_toolbox's map publisher under DDS and Zenoh.
        self.create_subscription(OccupancyGrid, map_topic, self.on_map,
                                 QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE))
        self.create_subscription(PointCloud2, input_topic, self.on_cloud, qos_profile_sensor_data)
        self.create_service(Trigger, SAVE_SERVICE, self.on_save)
        self.serialize = self.create_client(_serialize_type(), self.serialize_service)
        steady = Clock(clock_type=ClockType.STEADY_TIME)
        self.create_timer(1.0, self.publish_map, clock=steady)
        if self.passage_period_s > 0:
            self.create_timer(self.passage_period_s, self.check_passages, clock=steady)
        if self.autosave_period_s > 0:
            self.create_timer(self.autosave_period_s, self.autosave, clock=steady)
        self.get_logger().info(
            f'Mapping in {self.map_frame}; saving to {self.output_root} '
            f'(autosave every {self.autosave_period_s:.0f} s, service {SAVE_SERVICE})')

    # --- inputs ---------------------------------------------------------

    def on_map(self, grid):
        self.grid = grid
        self.changed_since_save = True

    def on_cloud(self, msg):
        now = time.monotonic()
        if now - self.last_integrated < self.integrate_period_s:
            return
        stamp = Time.from_msg(msg.header.stamp)
        try:
            cloud_tf = self.tf.lookup_transform(self.map_frame, msg.header.frame_id, stamp)
            robot_tf = self.tf.lookup_transform(self.map_frame, self.base_frame, stamp)
        except TransformException as error:
            self.get_logger().warning(f'Waiting for TF {self.map_frame} (slam_toolbox): {error}',
                                      throttle_duration_sec=10.0)
            return
        self.last_integrated = now
        points = cloud_xyz(msg)
        if not len(points):
            return
        points = transform_points(points, cloud_tf.transform)
        robot = robot_tf.transform.translation
        near = np.hypot(points[:, 0] - robot.x, points[:, 1] - robot.y) <= self.max_range
        keep = near & (points[:, 2] >= self.min_z) & (points[:, 2] <= self.max_z)
        if self.voxels.add(points[keep]):
            self.cloud_dirty = True
        if self.voxels.full:
            self.get_logger().warning(f'3D map limit of {self.voxels.limit} voxels reached; '
                                      'new areas are only in the 2D map', once=True)
        q = robot_tf.transform.rotation
        pose = (stamp.nanoseconds, robot.x, robot.y, robot.z, q.x, q.y, q.z, q.w)
        last = self.trajectory[-1] if self.trajectory else None
        if (last is None or math.hypot(pose[1] - last[1], pose[2] - last[2]) > 0.05
                or abs(math.remainder(yaw_of(q) - _yaw(last), math.tau)) > 0.05):
            self.trajectory.append(pose)
        self.changed_since_save = True

    # --- outputs --------------------------------------------------------

    def publish_map(self):
        header = Header(stamp=self.get_clock().now().to_msg(), frame_id=self.map_frame)
        now = time.monotonic()
        if self.cloud_dirty and now - self.last_cloud_publish >= self.cloud_period_s:
            cloud = self.voxels.cloud()
            self.cloud_pub.publish(point_cloud2.create_cloud_xyz32(
                header, cloud[cloud[:, 2] >= self.display_min_z]))
            self.cloud_dirty = False
            self.last_cloud_publish = now
        if self.trajectory and self.path_pub.get_subscription_count():
            stride = max(1, len(self.trajectory) // 2000)
            path = RosPath(header=header)
            for stamp, x, y, z, qx, qy, qz, qw in self.trajectory[::stride]:
                pose = PoseStamped(header=Header(stamp=Time(nanoseconds=stamp).to_msg(),
                                                 frame_id=self.map_frame))
                pose.pose.position.x, pose.pose.position.y, pose.pose.position.z = x, y, z
                (pose.pose.orientation.x, pose.pose.orientation.y,
                 pose.pose.orientation.z, pose.pose.orientation.w) = qx, qy, qz, qw
                path.poses.append(pose)
            self.path_pub.publish(path)

    def check_passages(self):
        """Re-check clear widths when the 2D map changed; publish the markers."""
        if self.grid is None or self.grid is self.checked_grid:
            return self.passages
        try:
            passages = grid_passages(self.grid, self.passage_params)
        except ValueError as error:
            self.get_logger().warning(f'Passage check skipped: {error}', once=True)
            return self.passages
        failing = sum(not p.ok for p in passages)
        if failing != sum(not p.ok for p in self.passages):
            log = self.get_logger().warning if failing else self.get_logger().info
            log(f'{failing} passage(s) narrower than '
                f'{self.passage_params.required_width:.2f} m (of {len(passages)} checked)')
        self.passages, self.checked_grid = passages, self.grid
        self.passages_pub.publish(passage_markers(
            passages, self.map_frame, self.passage_params.required_width))
        return passages

    def save(self, with_posegraph=True):
        """Save everything; returns (ok, message)."""
        if self.grid is None and not len(self.voxels):
            return False, 'Nothing to save yet: no map from slam_toolbox and no 3D points'
        if self.session is None:
            self.session = new_session_dir(self.output_root)
        extra = {'voxel_size_m': self.voxels.size, 'voxel_min_hits': self.voxels.min_hits}
        if with_posegraph and self.serialize.service_is_ready():
            request = self.serialize.srv_type.Request()
            request.filename = str(self.session / 'slam_posegraph')
            self.serialize.call_async(request)   # slam_toolbox writes .posegraph/.data itself
            self.last_posegraph = time.monotonic()
        if self.grid is not None:
            passages = self.check_passages()
            required = self.passage_params.required_width
            grid = self.grid.info
            cells = np.asarray(self.grid.data, dtype=np.int8).reshape(grid.height, grid.width)
            origin = (grid.origin.position.x, grid.origin.position.y)
            replace_file(self.session / 'passages.csv',
                         lambda path: write_csv(path, passages, required))
            replace_file(self.session / 'passages.png', lambda path: render_png(
                path, cells, grid.resolution, origin, passages, required))
            extra.update({'passages_checked': len(passages),
                          'passages_too_narrow': sum(not p.ok for p in passages),
                          'passage_required_width_m': required})
        info = save_map(self.session, self.map_frame, self.base_frame, self.grid,
                        self.voxels.cloud(), self.trajectory, extra)
        self.changed_since_save = False
        area = info.get('free_area_m2', 0.0)
        narrow = info.get('passages_too_narrow')
        return True, (f'{self.session}: {area:.0f} m² mapped, {info["cloud_points"]} 3D points, '
                      f'{info["distance_driven_m"]:.1f} m driven'
                      + (f', {narrow} passage(s) too narrow' if narrow else ''))

    def on_save(self, _request, response):
        try:
            response.success, response.message = self.save()
        except OSError as error:
            response.success, response.message = False, f'Save failed: {error}'
        (self.get_logger().info if response.success else self.get_logger().warning)(
            response.message)
        return response

    def autosave(self):
        if not self.changed_since_save:
            return
        try:
            due = time.monotonic() - self.last_posegraph >= self.posegraph_period_s
            ok, message = self.save(with_posegraph=due)
        except OSError as error:
            self.get_logger().error(f'Autosave failed: {error}')
            return
        if ok:
            # Every 10 s would flood the terminal: log about once a minute.
            log = self.get_logger().info if due else self.get_logger().debug
            log(f'Autosaved {message}')

    def destroy_node(self):
        # Final save on Ctrl+C. slam_toolbox may already be stopping: no pose graph.
        if self.changed_since_save:
            try:
                ok, message = self.save(with_posegraph=False)
                if ok:
                    print(f'[raphael_twin_mapper] Saved map to {message}', flush=True)
            except OSError as error:
                print(f'[raphael_twin_mapper] Final save failed: {error}', flush=True)
        super().destroy_node()


def _yaw(pose):
    _, _, _, _, qx, qy, qz, qw = pose
    return math.atan2(2.0 * (qw * qz + qx * qy), 1.0 - 2.0 * (qy * qy + qz * qz))


def _serialize_type():
    from slam_toolbox.srv import SerializePoseGraph
    return SerializePoseGraph


def main():
    run(TwinMapper)
