import math
import os
from pathlib import Path

# Never join the robot's Zenoh graph from tests (see test_live_twin.py).
os.environ['RMW_IMPLEMENTATION'] = 'rmw_fastrtps_cpp'
os.environ['ROS_LOCALHOST_ONLY'] = '1'
os.environ['ROS_DOMAIN_ID'] = '173'
os.environ.pop('ZENOH_CONFIG_OVERRIDE', None)

import numpy as np  # noqa: E402
import pytest  # noqa: E402
import yaml  # noqa: E402
from std_msgs.msg import Header  # noqa: E402
from visualization_msgs.msg import Marker  # noqa: E402

from raphael_lidar_bringup.cloud_utils import outside_box  # noqa: E402
from raphael_lidar_bringup.object_detection import (  # noqa: E402
    DetectionParams, ObjectTracker, TrackerParams, classify, describe, detect_objects,
    oriented_footprint)
from raphael_lidar_bringup.object_detector import (  # noqa: E402
    COLOURS, detections_message, markers_message, object_rgb, obstacle_cloud)
from raphael_lidar_bringup.safety import FORBIDDEN_TOPICS  # noqa: E402


PACKAGE = Path(__file__).resolve().parents[1]


# --- robot body filter ------------------------------------------------------

def _fusion_params():
    config = yaml.safe_load((PACKAGE / 'config/live_perception.yaml').read_text())
    return config['raphael_lidar_fusion']['ros__parameters']


def test_body_box_covers_measured_self_hits_and_keeps_the_floor_outside():
    params = _fusion_params()
    assert params['self_filter'] is True
    lo, hi = params['self_filter_min'], params['self_filter_max']
    # Corners of the self-hit extent measured live on 2026-12-10 with the
    # calibrated mount (raphael_base_link).
    self_hits = np.array([[x, y, z] for x in (-0.25, 0.26) for y in (-0.32, 0.32)
                          for z in (0.07, 0.27)])
    assert not outside_box(self_hits, lo, hi).any()
    keep = np.array([[0.6, 0.0, 0.0],     # floor in front of the robot
                     [-0.6, 0.2, 0.01],   # floor behind
                     [0.0, 0.5, 0.3],     # something beside the robot
                     [0.1, 0.0, 0.9]])    # something above the sensors
    assert outside_box(keep, lo, hi).all()


def test_outside_box_rejects_inverted_boxes():
    with pytest.raises(ValueError):
        outside_box(np.zeros((1, 3)), [0, 0, 0], [0, 1, 1])


# --- detection on a synthetic room ------------------------------------------

def _grid(x0, x1, y0, y1, step):
    xs, ys = np.meshgrid(np.arange(x0, x1, step), np.arange(y0, y1, step))
    return xs.ravel(), ys.ravel()


def _box_surface(cx, cy, length, width, height, step=0.03):
    pts = []
    for z in np.arange(0.0, height + 1e-9, step):
        for x in np.arange(cx - length / 2, cx + length / 2 + 1e-9, step):
            pts += [(x, cy - width / 2, z), (x, cy + width / 2, z)]
        for y in np.arange(cy - width / 2, cy + width / 2 + 1e-9, step):
            pts += [(cx - length / 2, y, z), (cx + length / 2, y, z)]
    x, y = _grid(cx - length / 2, cx + length / 2, cy - width / 2, cy + width / 2, step)
    pts += list(zip(x, y, np.full(len(x), height)))
    return np.array(pts)


def _cylinder(cx, cy, radius, height, step=0.03):
    angles = np.arange(0, 2 * math.pi, step / radius)
    zs = np.arange(0.0, height, step)
    a, z = np.meshgrid(angles, zs)
    return np.column_stack([cx + radius * np.cos(a.ravel()), cy + radius * np.sin(a.ravel()),
                            z.ravel()])


def _room(side_drop=False):
    x, y = _grid(-4.5, 8.0, -4.5, 4.5, 0.05)
    # A full-width 5 % ramp rising along +x from x = 4 (a ramp up to a landing).
    # side_drop: only the strip y < -2.5 rises, so its side is an open drop-off.
    on_ramp = (x > 4.0) & ((y < -2.5) if side_drop else True)
    z = np.where(on_ramp, 0.05 * (x - 4.0), 0.0)
    floor = np.column_stack([x, y, z])
    cx, cy = _grid(-4.5, 8.0, -4.5, 4.5, 0.15)
    ceiling = np.column_stack([cx, cy, np.full(len(cx), 2.6)])
    wy, wz = _grid(-4.0, 4.0, 0.0, 2.6, 0.05)
    wall = np.column_stack([np.full(len(wy), -4.0), wy, wz])
    person = _cylinder(3.0, 0.0, 0.25, 1.7)
    box = _box_surface(2.0, 2.0, 0.6, 0.4, 0.5)
    threshold = _box_surface(1.5, -1.5, 0.4, 0.3, 0.18)
    return np.vstack([floor, ceiling, wall, person, box, threshold])


def _nearest(objects, x, y):
    return min(objects, key=lambda obj: math.hypot(obj.center[0] - x, obj.center[1] - y))


def test_room_objects_are_found_measured_and_classified():
    objects, mask = detect_objects(_room(), (0.0, 0.0), DetectionParams())
    assert mask.any()
    person = _nearest(objects, 3.0, 0.0)
    assert person.label == 'person-sized'
    assert person.size[2] == pytest.approx(1.7, abs=0.06)
    assert max(person.size[:2]) == pytest.approx(0.5, abs=0.08)
    box = _nearest(objects, 2.0, 2.0)
    assert box.label == 'obstacle'
    assert sorted(box.size[:2]) == pytest.approx([0.4, 0.6], abs=0.06)
    assert box.size[2] == pytest.approx(0.5, abs=0.05)
    assert box.distance == pytest.approx(math.hypot(1.7, 1.8), abs=0.05)
    low = _nearest(objects, 1.5, -1.5)
    assert low.label == 'low obstacle'
    assert low.size[2] == pytest.approx(0.18, abs=0.04)
    wall = _nearest(objects, -4.0, 0.0)
    assert wall.label == 'wall'
    # Neither the ramp nor the ceiling becomes an object.
    assert not [obj for obj in objects if obj.center[0] > 4.0]
    assert all(obj.center[2] + obj.size[2] / 2 < 2.4 for obj in objects)
    assert [obj.distance for obj in objects] == sorted(obj.distance for obj in objects)


def test_mirror_points_below_a_glossy_floor_do_not_create_objects():
    rng = np.random.default_rng(3)
    x, y = _grid(-4.0, 4.0, -4.0, 4.0, 0.05)
    floor = np.column_stack([x, y, rng.normal(0.0, 0.01, len(x))])
    # 4 % of returns mirrored 5-50 cm below the floor, as measured live.
    mirrors = floor[rng.random(len(floor)) < 0.04].copy()
    mirrors[:, 2] = -rng.uniform(0.05, 0.5, len(mirrors))
    objects, mask = detect_objects(np.vstack([floor, mirrors]), (0.0, 0.0), DetectionParams())
    assert objects == []
    assert mask.mean() < 0.001  # a few isolated floor points may pass; no object forms


def test_open_ramp_side_shows_up_as_a_low_drop_off():
    objects, _ = detect_objects(_room(side_drop=True), (0.0, 0.0), DetectionParams())
    edges = [obj for obj in objects if obj.center[0] > 4.0]
    assert edges and all(obj.label == 'low obstacle' for obj in edges)
    edge = max(edges, key=lambda obj: obj.size[0])
    assert edge.center[1] == pytest.approx(-2.6, abs=0.25)  # along the ramp's open side
    assert abs(math.cos(edge.yaw)) > 0.95                    # runs along x


def test_objects_cut_by_the_field_of_view_are_flagged_top_hidden():
    # Inverted Livox at 0.273 m sees at most 7.3 deg above horizontal: a 1.7 m
    # person at 3 m is visible only up to ~0.66 m.
    params = DetectionParams(sensor_height=0.273, fov_up_deg=7.3)
    ceiling = lambda pts: pts[:, 2] < 0.273 + np.hypot(pts[:, 0], pts[:, 1]) * math.tan(  # noqa
        math.radians(7.3))
    scene = _room()
    seen = scene[ceiling(scene)]
    objects, _ = detect_objects(seen, (0.0, 0.0), params)
    person = _nearest(objects, 3.0, 0.0)
    assert not person.top_visible
    assert person.label == 'obstacle' and person.class_id == 'obstacle/top-hidden'
    assert person.size[2] < 0.75  # a lower bound only
    assert '\u2265' in describe(person)
    low = _nearest(objects, 1.5, -1.5)  # 0.18 m tall, well below the limit at 2 m
    assert low.top_visible and low.class_id == 'low obstacle'


def test_detection_respects_max_range_and_handles_empty_input():
    params = DetectionParams(max_range=2.5)
    objects, _ = detect_objects(_room(), (0.0, 0.0), params)
    assert all(obj.distance <= 2.5 for obj in objects)
    assert detect_objects(np.empty((0, 3)), (0, 0))[0] == []


def test_footprint_box_follows_object_orientation():
    yaw = 0.6
    local = np.column_stack([np.repeat(np.linspace(-0.5, 0.5, 30), 10),
                             np.tile(np.linspace(-0.1, 0.1, 10), 30)])
    rotation = np.array([[math.cos(yaw), -math.sin(yaw)], [math.sin(yaw), math.cos(yaw)]])
    centre, length, width, found = oriented_footprint(local @ rotation.T + [2.0, 1.0])
    assert centre == pytest.approx([2.0, 1.0], abs=1e-6)
    assert (length, width) == pytest.approx((1.0, 0.2), abs=1e-6)
    assert math.cos(2 * (found - yaw)) == pytest.approx(1.0, abs=1e-6)  # axis, either sign


@pytest.mark.parametrize('size,label', [
    ((3.0, 0.2, 2.4), 'wall'), ((3.0, 0.9, 1.0), 'structure'), ((1.3, 0.5, 1.9), 'structure'),
    ((0.5, 0.4, 1.7), 'person-sized'), ((0.4, 0.3, 0.1), 'low obstacle'),
    ((0.8, 0.6, 0.75), 'obstacle')])
def test_size_classes(size, label):
    assert classify(*size, DetectionParams()) == label


# --- output messages --------------------------------------------------------

def test_detection_and_marker_messages():
    objects, _ = detect_objects(_room(), (0.0, 0.0), DetectionParams())
    header = Header(frame_id='raphael_odom')
    detections = detections_message(objects, header)
    assert len(detections.detections) == len(objects)
    first = detections.detections[0]
    assert first.results[0].hypothesis.class_id == objects[0].label
    assert first.bbox.size.z == pytest.approx(objects[0].size[2])
    markers = markers_message(objects, 'raphael_odom').markers
    assert markers[0].action == Marker.DELETEALL
    labels = [m for m in markers if m.type == Marker.TEXT_VIEW_FACING]
    assert len(labels) == sum(obj.label not in ('structure', 'wall') for obj in objects)
    assert any('person-sized' in m.text for m in labels)
    edges = [m for m in markers if m.ns == 'object_edges']
    assert len(edges) == len(objects) and all(len(m.points) == 24 for m in edges)
    hidden = markers_message(objects, 'raphael_odom', show_structures=False).markers
    assert len(hidden) == 1 + 3 * len(labels)
    # Each class has its own hue, and none of them is green.
    colours = {obj.label: object_rgb(obj) for obj in objects}
    assert len(set(colours.values())) == len(colours)
    assert all(g < max(r, b) for r, g, b in COLOURS_RGB)


COLOURS_RGB = [value[:3] for value in COLOURS.values()]


def test_obstacle_cloud_colours_points_by_object():
    from sensor_msgs_py import point_cloud2
    points = _room()
    objects, mask = detect_objects(points, (0.0, 0.0), DetectionParams())
    cloud = obstacle_cloud(points, mask, objects, Header(frame_id='raphael_odom'))
    members = np.zeros(len(points), dtype=bool)
    for obj in objects:
        members[obj.indices] = True
    assert cloud.width == (members & mask).sum() > 0    # noise points are left out
    rgb = point_cloud2.read_points_numpy(cloud, field_names=['rgb']).view(np.uint32).ravel()
    person = _nearest(objects, 3.0, 0.0)
    r, g, b = (round(c * 255) for c in object_rgb(person))
    assert ((rgb >> 16) & 255 == r).any() and ((rgb >> 8) & 255 == g).any()
    assert len(np.unique(rgb)) >= 3


# --- tracking ---------------------------------------------------------------

def _shifted(objects, dx):
    from dataclasses import replace
    return [replace(obj, center=obj.center + [dx, 0.0, 0.0]) for obj in objects]


def test_tracker_keeps_ids_and_drops_one_frame_noise():
    objects, _ = detect_objects(_room(), (0.0, 0.0), DetectionParams())
    tracker = ObjectTracker(TrackerParams(min_hits=2))
    assert tracker.update(objects) == []            # not confirmed yet
    first = tracker.update(_shifted(objects, 0.05))
    assert len(first) == len(objects)
    ids = {round(obj.center[0], 1): obj.track_id for obj in first}
    assert len(set(ids.values())) == len(objects) and min(ids.values()) >= 1
    second = tracker.update(_shifted(objects, 0.10))
    assert {obj.track_id for obj in second} == set(ids.values())
    assert all(obj.track_id >= 0 and f'#{obj.track_id}' in describe(obj) for obj in second)
    # A one-frame blip is never reported.
    from dataclasses import replace
    blip = replace(objects[0], center=np.array([9.0, 9.0, 0.3]))
    third = tracker.update(_shifted(objects, 0.10) + [blip])
    assert len(third) == len(objects)


def test_tracker_votes_the_class_so_labels_do_not_flicker():
    from dataclasses import replace
    objects, _ = detect_objects(_room(), (0.0, 0.0), DetectionParams())
    person = _nearest(objects, 3.0, 0.0)
    tracker = ObjectTracker(TrackerParams(min_hits=1))
    for _ in range(4):
        tracker.update([person])
    flicker = tracker.update([replace(person, label='obstacle')])
    assert flicker[0].label == 'person-sized'


def test_detector_node_publishes_only_perception_topics():
    import rclpy
    from raphael_lidar_bringup.object_detector import ObjectDetector
    context = rclpy.Context()
    rclpy.init(context=context)
    try:
        node = ObjectDetector(node_name='detector_probe', context=context)
        topics = {pub.topic_name for pub in node.publishers}
        assert {'/raphael/perception/objects', '/raphael/perception/object_markers',
                '/raphael/perception/obstacle_points'} <= topics
        assert not topics & FORBIDDEN_TOPICS
        node.destroy_node()
    finally:
        rclpy.shutdown(context=context)


def test_live_launch_needs_fusion_for_detection():
    from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
    try:
        share = Path(get_package_share_directory('raphael_lidar_bringup'))
    except PackageNotFoundError:
        pytest.skip('raphael_lidar_bringup is not installed in this environment')
    import importlib.util
    from launch import LaunchContext
    from launch.actions import DeclareLaunchArgument
    from launch_ros.actions import Node
    spec = importlib.util.spec_from_file_location(
        'live_twin_launch', share / 'launch' / 'raphael_live_twin.launch.py')
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    context = LaunchContext()
    for entity in module.generate_launch_description().entities:
        if isinstance(entity, DeclareLaunchArgument):
            context.launch_configurations[entity.name] = ''.join(
                part.perform(context) for part in entity.default_value)
    context.launch_configurations['use_rviz'] = 'false'
    executables = {action.node_executable for action in module.launch_nodes(context)
                   if isinstance(action, Node)}
    assert {'raphael_lidar_fusion', 'raphael_object_detector'} <= executables
    context.launch_configurations['fusion'] = 'false'
    with pytest.raises(ValueError, match='needs fusion'):
        module.launch_nodes(context)


def test_tracker_keeps_showing_an_object_through_short_misses():
    objects, _ = detect_objects(_room(), (0.0, 0.0), DetectionParams())
    person = _nearest(objects, 3.0, 0.0)
    tracker = ObjectTracker(TrackerParams(min_hits=2, max_missed=3))
    tracker.update([person])
    track_id = tracker.update([person])[0].track_id
    for _ in range(3):                       # the sparse scan misses it for 0.3 s
        coasting = tracker.update([])
        assert [obj.track_id for obj in coasting] == [track_id]
        assert coasting[0].indices is None   # no stale points to colour
    assert tracker.update([]) == []          # gone after max_missed frames
    assert tracker.update([person]) == []    # comes back as a new, unconfirmed track


def test_tracker_label_is_sticky_and_top_hidden_is_voted():
    from dataclasses import replace
    objects, _ = detect_objects(_room(), (0.0, 0.0), DetectionParams())
    wall = _nearest(objects, -4.0, 0.0)
    tracker = ObjectTracker(TrackerParams(min_hits=1))
    sequence = ['wall', 'structure', 'wall', 'structure', 'wall', 'structure']
    shown = [tracker.update([replace(wall, label=label)])[0].label for label in sequence]
    assert shown == ['wall'] * len(sequence)          # never flips on a tie
    for _ in range(3):
        shown = tracker.update([replace(wall, label='structure')])[0].label
    assert shown == 'structure'                       # a clear majority does switch
    hidden = tracker.update([replace(wall, label='structure', top_visible=False)])[0]
    assert hidden.top_visible                         # one hidden frame is outvoted
