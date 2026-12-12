"""Detect objects around the robot from the body-filtered, fused LiDAR cloud.

Input: /raphael/lidar/unified_cloud (from raphael_lidar_fusion, any frame).
Each cloud is moved into fixed_frame (raphael_odom: gravity aligned, floor at
z = 0) with TF, a short window of clouds is accumulated for density (the
window uses robot message stamps, never the laptop clock), and
object_detection.detect_objects() runs on the result.

Outputs (fixed_frame):
  /raphael/perception/objects          vision_msgs/Detection3DArray
  /raphael/perception/object_markers   visualization_msgs/MarkerArray
  /raphael/perception/obstacle_points  sensor_msgs/PointCloud2 (points of the
                                       reported objects, rgb = object colour)

Colours: the hue says the class (COLOURS), the shade tells neighbouring
objects of the same class apart (it cycles with the track id). Boxes, outline,
label and points of one object share its colour.
Display-only: no publisher on robot command topics can be created.
"""

from collections import deque
import math

from geometry_msgs.msg import Point, Quaternion
import numpy as np
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import PointCloud2, PointField
from std_msgs.msg import ColorRGBA, Header
from tf2_ros import Buffer, TransformException, TransformListener
from vision_msgs.msg import Detection3D, Detection3DArray, ObjectHypothesisWithPose
from visualization_msgs.msg import Marker, MarkerArray

from .cloud_utils import cloud_xyz
from .lidar_fusion import transform_points
from .node_runner import run
from .object_detection import (
    DetectionParams, ObjectTracker, TrackerParams, describe, detect_objects)
from .safety import DisplayOnlyNode
from .topics import UNIFIED_CLOUD


OBJECTS_TOPIC = '/raphael/perception/objects'
MARKERS_TOPIC = '/raphael/perception/object_markers'
OBSTACLE_POINTS_TOPIC = '/raphael/perception/obstacle_points'

# Class hue (r, g, b) and box fill alpha. No green: the floor grid, odometry
# and height-coloured clouds use it, and it hides detections.
COLOURS = {
    'person-sized': (1.00, 0.20, 0.80, 0.35),   # magenta
    'obstacle': (1.00, 0.50, 0.05, 0.30),       # orange
    'low obstacle': (1.00, 0.90, 0.10, 0.40),   # yellow (trip hazard)
    'wall': (0.30, 0.55, 1.00, 0.10),           # blue
    'structure': (0.65, 0.40, 1.00, 0.15),      # violet
}
SHADES = (1.0, 0.7, 1.35, 0.85, 1.2)            # <1 darker, >1 lighter
LABELLED = ('person-sized', 'obstacle', 'low obstacle')
BOX_EDGES = ((0, 1), (1, 3), (3, 2), (2, 0), (4, 5), (5, 7), (7, 6), (6, 4),
             (0, 4), (1, 5), (2, 6), (3, 7))


def object_rgb(obj):
    """Class hue, shaded by track id so neighbours of one class differ."""
    r, g, b, _ = COLOURS.get(obj.label, COLOURS['obstacle'])
    k = SHADES[max(obj.track_id, 0) % len(SHADES)]
    if k <= 1.0:
        return r * k, g * k, b * k
    return tuple(c + (1.0 - c) * (k - 1.0) for c in (r, g, b))


def box_corners(obj):
    """The 8 corners of an object's box; index bits = (x, y, z) side."""
    c, s = math.cos(obj.yaw), math.sin(obj.yaw)
    half = np.maximum(np.asarray(obj.size, dtype=float), 0.02) / 2.0
    corners = []
    for sx in (-1, 1):
        for sy in (-1, 1):
            for sz in (-1, 1):
                lx, ly = sx * half[0], sy * half[1]
                corners.append(Point(x=float(obj.center[0] + c * lx - s * ly),
                                     y=float(obj.center[1] + s * lx + c * ly),
                                     z=float(obj.center[2] + sz * half[2])))
    return corners


def yaw_quaternion(yaw):
    return Quaternion(x=0.0, y=0.0, z=math.sin(yaw / 2.0), w=math.cos(yaw / 2.0))


def detections_message(objects, header):
    message = Detection3DArray(header=header)
    for index, obj in enumerate(objects):
        detection = Detection3D(header=header,
                                id=str(obj.track_id if obj.track_id >= 0 else index))
        hypothesis = ObjectHypothesisWithPose()
        hypothesis.hypothesis.class_id = obj.class_id
        hypothesis.hypothesis.score = float(obj.score)
        hypothesis.pose.pose.position = Point(x=float(obj.center[0]), y=float(obj.center[1]),
                                              z=float(obj.center[2]))
        hypothesis.pose.pose.orientation = yaw_quaternion(obj.yaw)
        detection.results.append(hypothesis)
        detection.bbox.center = hypothesis.pose.pose
        detection.bbox.size.x, detection.bbox.size.y, detection.bbox.size.z = (
            float(value) for value in obj.size)
        message.detections.append(detection)
    return message


def markers_message(objects, frame, show_structures=True, text_size=0.14):
    """Per object: translucent box (objects), outline (object_edges) and, for
    the non-structural classes, a label (object_labels), all in its colour."""
    markers = MarkerArray()
    clear = Marker(action=Marker.DELETEALL)
    clear.header.frame_id = frame
    markers.markers.append(clear)
    for index, obj in enumerate(objects):
        if obj.label in ('structure', 'wall') and not show_structures:
            continue
        r, g, b = object_rgb(obj)
        alpha = COLOURS.get(obj.label, COLOURS['obstacle'])[3]
        box = Marker(ns='objects', id=index, type=Marker.CUBE, action=Marker.ADD)
        box.header.frame_id = frame  # zero stamp: drawn with the latest TF
        box.pose.position = Point(x=float(obj.center[0]), y=float(obj.center[1]),
                                  z=float(obj.center[2]))
        box.pose.orientation = yaw_quaternion(obj.yaw)
        box.scale.x, box.scale.y, box.scale.z = (float(max(value, 0.02)) for value in obj.size)
        box.color = ColorRGBA(r=r, g=g, b=b, a=alpha)
        markers.markers.append(box)
        edges = Marker(ns='object_edges', id=index, type=Marker.LINE_LIST, action=Marker.ADD)
        edges.header.frame_id = frame
        edges.pose.orientation.w = 1.0
        edges.scale.x = 0.025 if obj.label in LABELLED else 0.015
        corners = box_corners(obj)
        edges.points = [corners[i] for edge in BOX_EDGES for i in edge]
        edges.color = ColorRGBA(r=r, g=g, b=b, a=1.0)
        markers.markers.append(edges)
        if obj.label not in LABELLED:
            continue
        label = Marker(ns='object_labels', id=index, type=Marker.TEXT_VIEW_FACING,
                       action=Marker.ADD)
        label.header.frame_id = frame
        label.pose.position = Point(x=float(obj.center[0]), y=float(obj.center[1]),
                                    z=float(obj.ground_z + obj.size[2] + 0.15))
        label.pose.orientation.w = 1.0
        label.scale.z = text_size
        # Lighter than the box so the text stays readable on a dark background.
        label.color = ColorRGBA(r=0.5 + r / 2, g=0.5 + g / 2, b=0.5 + b / 2, a=1.0)
        label.text = describe(obj)
        markers.markers.append(label)
    return markers


def obstacle_cloud(points, mask, objects, header):
    """Points of the reported objects as x, y, z, rgb, each in its object's colour.

    Obstacle points that belong to no reported object (sparse noise, clusters
    not confirmed yet) are left out: they change every frame and sparkle.
    """
    rgb = np.zeros((len(points), 3))
    member = np.zeros(len(points), dtype=bool)
    for obj in objects:
        if obj.indices is not None:
            rgb[obj.indices] = object_rgb(obj)
            member[obj.indices] = True
    keep = np.flatnonzero(member & mask)
    packed = np.round(np.clip(rgb[keep], 0.0, 1.0) * 255).astype(np.uint32)
    packed = (packed[:, 0] << 16) | (packed[:, 1] << 8) | packed[:, 2]
    data = np.empty(len(keep), dtype=[('x', '<f4'), ('y', '<f4'), ('z', '<f4'),
                                      ('rgb', '<u4')])
    data['x'], data['y'], data['z'] = points[keep, 0], points[keep, 1], points[keep, 2]
    data['rgb'] = packed
    fields = [PointField(name=name, offset=4 * idx, datatype=PointField.FLOAT32, count=1)
              for idx, name in enumerate(('x', 'y', 'z', 'rgb'))]
    return PointCloud2(header=header, height=1, width=len(keep), fields=fields,
                       is_bigendian=False, point_step=16, row_step=16 * len(keep),
                       data=data.tobytes(), is_dense=True)


class ObjectDetector(DisplayOnlyNode):
    def __init__(self, node_name='raphael_object_detector', **kwargs):
        super().__init__(node_name, **kwargs)
        self.fixed_frame = self.declare_parameter('fixed_frame', 'raphael_odom').value
        self.base_frame = self.declare_parameter('base_frame', 'raphael_base_link').value
        self.window_ns = round(float(self.declare_parameter('window_s', 0.3).value) * 1e9)
        self.show_structures = bool(self.declare_parameter('show_structures', True).value)
        defaults = DetectionParams()
        self.params = DetectionParams(**{
            name: type(value)(self.declare_parameter(name, value).value)
            for name, value in vars(defaults).items()})
        tracking = TrackerParams()
        self.tracker = ObjectTracker(TrackerParams(**{
            name: type(value)(self.declare_parameter(f'track_{name}', value).value)
            for name, value in vars(tracking).items()}))
        input_topic = self.declare_parameter('input_topic', UNIFIED_CLOUD).value

        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)
        self.window = deque()
        self.objects_pub = self.create_publisher(Detection3DArray, OBJECTS_TOPIC, 10)
        self.markers_pub = self.create_publisher(MarkerArray, MARKERS_TOPIC, 10)
        self.points_pub = self.create_publisher(PointCloud2, OBSTACLE_POINTS_TOPIC,
                                                qos_profile_sensor_data)
        self.create_subscription(PointCloud2, input_topic, self.on_cloud, qos_profile_sensor_data)

    def lookup(self, target, source, stamp):
        try:
            return self.tf.lookup_transform(target, source, stamp)
        except TransformException:
            try:
                return self.tf.lookup_transform(target, source, Time())
            except TransformException as error:
                self.get_logger().warning(f'No TF {target} <- {source}: {error}',
                                          throttle_duration_sec=5.0)
                return None

    def on_cloud(self, msg):
        stamp = Time.from_msg(msg.header.stamp)
        cloud_tf = self.lookup(self.fixed_frame, msg.header.frame_id, stamp)
        robot_tf = self.lookup(self.fixed_frame, self.base_frame, stamp)
        if cloud_tf is None or robot_tf is None:
            return
        points = cloud_xyz(msg)
        if not len(points):
            return
        stamp_ns = stamp.nanoseconds
        self.window.append((stamp_ns, transform_points(points, cloud_tf.transform)))
        while self.window and stamp_ns - self.window[0][0] > self.window_ns:
            self.window.popleft()
        if self.window and self.window[0][0] > stamp_ns:  # stamps went backwards (replay loop)
            self.window = deque([self.window[-1]])
            self.tracker.reset()
        merged = np.vstack([entry[1] for entry in self.window])
        robot = robot_tf.transform.translation
        objects, mask = detect_objects(merged, (robot.x, robot.y), self.params)
        objects = self.tracker.update(objects)

        header = Header(stamp=msg.header.stamp, frame_id=self.fixed_frame)
        self.objects_pub.publish(detections_message(objects, header))
        if self.markers_pub.get_subscription_count():
            self.markers_pub.publish(markers_message(objects, self.fixed_frame,
                                                     self.show_structures))
        if self.points_pub.get_subscription_count():
            self.points_pub.publish(obstacle_cloud(merged, mask, objects, header))


def main():
    run(ObjectDetector)
