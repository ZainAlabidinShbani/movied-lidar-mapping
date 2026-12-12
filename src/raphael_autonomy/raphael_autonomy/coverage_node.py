"""Publish an advisory coverage viewpoint from site scope, Nav2 and survey grids."""

from math import atan2, cos, floor, isfinite, sin

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import OccupancyGrid
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from tf2_ros import Buffer, TransformException, TransformListener

from .coverage import choose_target
from .grid_alignment import align, grid_xy, world_xy


def unpack(message):
    info = message.info
    q = info.origin.orientation
    norm = q.x**2 + q.y**2 + q.z**2 + q.w**2
    if not isfinite(norm) or abs(norm - 1) > 0.01 or abs(q.x) + abs(q.y) > 0.001:
        raise ValueError('grid origin requires a planar unit quaternion')
    yaw = atan2(2 * q.w * q.z, 1 - 2 * q.z**2)
    shape = (info.origin.position.x, info.origin.position.y, yaw, info.resolution)
    if not all(isfinite(value) for value in shape) or info.resolution <= 0:
        raise ValueError('invalid grid origin or resolution')
    if not info.width or not info.height:
        raise ValueError('empty grid')
    raster = np.asarray(message.data, dtype=np.int16).reshape(info.height, info.width)
    return raster, shape


class CoverageAdvisor(Node):
    def __init__(self):
        super().__init__('coverage_advisor')
        self.declare_parameter('navigation_topic', '/global_costmap/costmap')
        self.declare_parameter('scope_topic', '/raphael/survey/scope')
        self.declare_parameter('survey_topic', '/raphael/survey/coverage_states')
        self.declare_parameter('base_frame', 'base_link')
        self.nav_timeout = 2.0
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)
        self.grids = {}
        snapshot_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        for key in ('navigation', 'scope', 'survey'):
            topic = self.get_parameter(f'{key}_topic').value
            self.create_subscription(OccupancyGrid, topic, self.on_grid(key), snapshot_qos)
        self.publisher = self.create_publisher(PoseStamped, '/raphael/survey/next_viewpoint', 1)
        self.create_timer(1.0, self.tick)

    def on_grid(self, key):
        def store(msg):
            self.grids[key] = msg

        return store

    def tick(self):
        if len(self.grids) != 3:
            return

        navigation = self.grids['navigation']
        scope = self.grids['scope']
        survey = self.grids['survey']
        frame = navigation.header.frame_id
        if not frame or any(grid.header.frame_id != frame for grid in (scope, survey)):
            return
        now = self.get_clock().now()
        stamp = Time.from_msg(navigation.header.stamp)
        age = (now - stamp).nanoseconds / 1e9
        if not stamp.nanoseconds or not 0 <= age <= self.nav_timeout:
            return
        try:
            traversability, grid = unpack(navigation)
            scope_mask = align(*unpack(scope), traversability.shape, grid) == 100
            # The survey mapper classifies all ray-observed cells (0 or 100).
            surveyed = align(*unpack(survey), traversability.shape, grid) >= 0
            tf = self.tf.lookup_transform(
                frame, self.get_parameter('base_frame').value, stamp, timeout=Duration())
        except (ValueError, TransformException):
            return
        position = tf.transform.translation
        column, row = grid_xy(position.x, position.y, grid)
        target = choose_target((traversability == 0) & scope_mask, surveyed, scope_mask,
                               (floor(row), floor(column)))
        if target is None:
            return
        msg = PoseStamped()
        msg.header.stamp = now.to_msg()
        msg.header.frame_id = frame
        msg.pose.position.x, msg.pose.position.y = world_xy(
            target.column + 0.5, target.row + 0.5, grid)
        half_yaw = (target.heading + grid[2]) / 2
        msg.pose.orientation.z = sin(half_yaw)
        msg.pose.orientation.w = cos(half_yaw)
        self.publisher.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = CoverageAdvisor()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
