"""Publish continuous 3D LiDAR clouds and odometry TF for the facility or legacy corridor."""

import math
import os
from xml.etree import ElementTree

import numpy as np
from geometry_msgs.msg import TransformStamped
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Empty, Header
from tf2_ros import TransformBroadcaster

from .corridor import VERTICES, wall_distances
from .facility_map import PATROL_LENGTH_M, patrol_pose, raycast_facility
from .topics import FRONT_CLOUD, REAR_CLOUD
from .node_runner import count_demo_simulators, run

TF_RATE_HZ = 50.0
CLOUD_RATE_HZ = 10.0


def rotation_matrix(roll, pitch, yaw):
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    return np.array([
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp, cp * sr, cp * cr],
    ])


class ScanDemo(Node):
    def __init__(self):
        super().__init__('raphael_scan_demo')
        self.base = self.declare_parameter('base_frame', 'base_link').value
        self.odom = self.declare_parameter('odom_frame', 'odom').value
        self.corridor = self.declare_parameter('corridor', False).value
        self.scene_mode = self.declare_parameter('scene_mode', 'facility').value
        self.patrol_speed = float(self.declare_parameter('patrol_speed_mps', 1.4).value)
        self.walls = VERTICES
        # 250-deg azimuth per mounted sensor gives overlapping 360-deg fused coverage.
        angles = np.linspace(-2.18, 2.18, 150)
        elevations = np.tan(np.deg2rad(np.linspace(-18, 36, 16)))
        self.horizontal = np.column_stack((np.cos(angles), np.sin(angles), np.zeros_like(angles)))
        self.fan = np.repeat(self.horizontal, len(elevations), axis=0)
        self.fan[:, 2] = np.tile(elevations, len(angles))
        self.fan /= np.linalg.norm(self.fan, axis=1, keepdims=True)
        self.rng = np.random.default_rng(7)

        description = ElementTree.fromstring(self.declare_parameter('robot_description', '').value)
        self.mounts = {}
        for sensor, name in ((57, 'front'), (58, 'rear')):
            joint = description.find(f"./joint[@name='{name}_lidar_mount']")
            frame = joint.find('child').attrib['link']
            origin = joint.find('origin').attrib
            xyz = np.array([float(value) for value in origin['xyz'].split()])
            rotation = rotation_matrix(*map(float, origin['rpy'].split()))
            self.mounts[sensor] = frame, xyz, rotation
        self.cloud_publishers = {
            sensor: self.create_publisher(PointCloud2, topic, qos_profile_sensor_data)
            for sensor, topic in ((57, FRONT_CLOUD), (58, REAR_CLOUD))
        }
        self.moving_tf = TransformBroadcaster(self)
        self.start = self.get_clock().now()
        self.lap_completed = False
        self.complete = self.create_publisher(
            Empty, '/raphael/survey/run_complete',
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
        )
        # Pose at 50 Hz so RViz (whose camera follows base_link) moves smoothly.
        # Ray casting takes ~45 ms, so the clouds run in their own callback group
        # on a second executor thread and never delay the pose updates.
        self.create_timer(1.0 / TF_RATE_HZ, self.publish_pose,
                          callback_group=MutuallyExclusiveCallbackGroup())
        self.create_timer(1.0 / CLOUD_RATE_HZ, self.publish_clouds,
                          callback_group=MutuallyExclusiveCallbackGroup())
        # Another simulator on this ROS domain publishes a second odom->base_link,
        # which makes the robot teleport in RViz and triggers early saves.
        self.duplicate_check = self.create_timer(2.0, self.check_duplicate_demo)

    def check_duplicate_demo(self):
        self.duplicate_check.cancel()
        if count_demo_simulators(self) > 1:
            domain = os.environ.get('ROS_DOMAIN_ID', '0')
            self.get_logger().fatal(
                f'Another Raphael demo is already running on ROS_DOMAIN_ID={domain}. '
                'Two simulators make the robot jump in RViz. Stop the other demo '
                "(pkill -INT -f 'ros2 launch raphael_lidar_bringup') or relaunch "
                'with a different ros_domain_id:=<n>.')
            # Raising here would be swallowed by Humble's MultiThreadedExecutor.
            # Shutting the context ends spin(); on_exit=Shutdown then stops the launch.
            self.context.try_shutdown()

    def pose_at(self, elapsed_s):
        if self.scene_mode == 'corridor':
            # Back-and-forth patrol on the legacy corridor at 0.5 m/s, after a 1 s pause.
            cycle = 156
            travel = max(elapsed_s / 0.1 - 10, 0.0) % (2 * cycle)
            forward = travel <= cycle
            along = travel if forward else 2 * cycle - travel
            return -3.9 + 0.05 * along, 0.0, 0.0 if forward else math.pi
        return patrol_pose(max(0.0, elapsed_s - 0.8) * self.patrol_speed)

    def lap_done(self, elapsed_s):
        if self.scene_mode == 'corridor':
            return elapsed_s >= 16.8
        return max(0.0, elapsed_s - 0.8) * self.patrol_speed >= PATROL_LENGTH_M + 1.5

    @staticmethod
    def transform(parent, child, x, y, z, yaw, stamp):
        transform = TransformStamped(header=Header(stamp=stamp, frame_id=parent), child_frame_id=child)
        transform.transform.translation.x = x
        transform.transform.translation.y = y
        transform.transform.translation.z = z
        transform.transform.rotation.z = math.sin(yaw / 2)
        transform.transform.rotation.w = math.cos(yaw / 2)
        return transform

    def cast_legacy_corridor(self, origin, rotation, rays):
        directions = rays @ rotation.T
        wall = wall_distances(origin[:2], directions[:, :2], self.walls)
        dz = directions[:, 2]
        vertical = np.full(len(rays), np.inf)
        delta = np.where(dz < 0, -origin[2], 2.5 - origin[2])
        np.divide(delta, dz, out=vertical, where=dz != 0)
        vertical[vertical < 0] = np.inf
        distance = np.minimum(wall, vertical)
        valid = np.isfinite(distance)
        return rays[valid] * distance[valid, None]

    def cast_facility(self, origin, rotation, rays):
        directions = rays @ rotation.T
        distance = raycast_facility(origin, directions, max_range=32.0)
        valid = np.isfinite(distance) & (distance >= 0.30)
        if not valid.any():
            return np.empty((0, 3), dtype=np.float32)
        d = distance[valid] + self.rng.normal(0.0, 0.003, size=int(valid.sum()))
        return (rays[valid] * d[:, None]).astype(np.float32)

    def now_pose(self):
        now = self.get_clock().now()
        elapsed_s = max(0.0, (now - self.start).nanoseconds * 1e-9)
        px, py, yaw = self.pose_at(elapsed_s)
        stamp = now.to_msg()
        self.moving_tf.sendTransform(self.transform(self.odom, self.base, px, py, 0.0, yaw, stamp))
        return elapsed_s, stamp, np.array([px, py]), yaw

    def publish_pose(self):
        elapsed_s, *_ = self.now_pose()
        if not self.lap_completed and self.lap_done(elapsed_s):
            self.lap_completed = True
            self.complete.publish(Empty())

    def publish_clouds(self):
        # Publish the pose at exactly this stamp first so the cloud has a transform.
        _, stamp, position, yaw = self.now_pose()
        base_rotation = rotation_matrix(0.0, 0.0, yaw)
        cast_fn = self.cast_legacy_corridor if self.scene_mode == 'corridor' else self.cast_facility
        for sensor, (frame, offset, mount_rotation) in self.mounts.items():
            origin = np.append(position, 0.0) + base_rotation @ offset
            rotation = base_rotation @ mount_rotation
            # Include a horizontal slice inside both converters' height limits.
            slice_offset = np.array([0.0, 0.0, 0.25])
            xyz = np.vstack((
                cast_fn(origin, rotation, self.fan),
                cast_fn(origin + rotation @ slice_offset, rotation, self.horizontal) + slice_offset,
            ))
            cloud = point_cloud2.create_cloud_xyz32(Header(stamp=stamp, frame_id=frame), xyz)
            self.cloud_publishers[sensor].publish(cloud)


def main():
    run(ScanDemo, executor_factory=lambda: MultiThreadedExecutor(num_threads=2))
