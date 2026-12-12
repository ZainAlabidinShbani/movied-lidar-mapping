import math
import os
from pathlib import Path

# Node tests must never join the robot's Zenoh graph: use an isolated local
# Fast DDS domain. rclpy loads the RMW at the first init, so set it before that.
os.environ['RMW_IMPLEMENTATION'] = 'rmw_fastrtps_cpp'
os.environ['ROS_LOCALHOST_ONLY'] = '1'
os.environ['ROS_DOMAIN_ID'] = '173'
os.environ.pop('ZENOH_CONFIG_OVERRIDE', None)

import numpy as np  # noqa: E402
import pytest  # noqa: E402
import yaml  # noqa: E402
from sensor_msgs.msg import PointCloud2, PointField  # noqa: E402

from raphael_lidar_bringup.cloud_utils import cloud_xyz  # noqa: E402
from raphael_lidar_bringup.extrinsics import load_live_mount  # noqa: E402
from raphael_lidar_bringup.lidar_fusion import returns_only  # noqa: E402
from raphael_lidar_bringup.mount_estimation import (  # noqa: E402
    choose_floor, mount_from_floor, prepare_points, ransac_horizontal_planes, yaml_snippet)
from raphael_lidar_bringup.safety import (  # noqa: E402
    FORBIDDEN_TOPICS, ForbiddenTopicError, check_publish_topic, check_remappings,
    is_forbidden_topic)
from raphael_lidar_bringup.twin_overlay import (  # noqa: E402
    GREEN, ORANGE, RED, battery_colour, format_overlay, odom_is_stale)


PACKAGE = Path(__file__).resolve().parents[1]


# --- overlay text -----------------------------------------------------------

def test_overlay_text_matches_the_specified_format():
    assert format_overlay(0.92, 0.0, 0.0, 0.0, 0.0) == \
        'Battery 92 % | v 0.00 m/s ω 0.00 rad/s | cmd v 0.00 ω 0.00'
    assert format_overlay(0.505, 0.4567, -0.123, 0.5, -0.25) == \
        'Battery 50 % | v 0.46 m/s ω -0.12 rad/s | cmd v 0.50 ω -0.25'


def test_overlay_text_handles_missing_negative_zero_and_stale():
    assert format_overlay(None, None, None, None, None) == \
        'Battery -- % | v -- m/s ω -- rad/s | cmd v -- ω --'
    assert 'v 0.00 m/s' in format_overlay(0.5, -0.001, 0.0, 0.0, 0.0)
    assert format_overlay(float('nan'), 0, 0, 0, 0).startswith('Battery -- %')
    assert format_overlay(0.9, 0, 0, 0, 0, stale=True).endswith(' | odom stale')


def test_battery_fraction_and_colours():
    assert format_overlay(1.0, 0, 0, 0, 0).startswith('Battery 100 %')
    assert format_overlay(87.0, 0, 0, 0, 0).startswith('Battery 87 %')  # 0-100 publisher
    assert battery_colour(0.92) == GREEN
    assert battery_colour(0.5) == GREEN
    assert battery_colour(0.35) == ORANGE
    assert battery_colour(0.1) == RED


def test_odom_staleness_ignores_laptop_clock_offset():
    hour = 3600 * 10**9
    robot_now = 1_796_894_259 * 10**9 + hour  # robot clock an hour ahead of the laptop
    assert not odom_is_stale(robot_now - 30_000_000, robot_now, 0.03)
    assert odom_is_stale(robot_now - 1_500_000_000, robot_now, 0.03)  # battery newer by 1.5 s
    assert odom_is_stale(robot_now, robot_now, 1.2)  # nothing received for 1.2 s
    assert odom_is_stale(None, robot_now, 0.0)


# --- forbidden-topic guard --------------------------------------------------

@pytest.mark.parametrize('topic', sorted(FORBIDDEN_TOPICS) + [
    '/raphael/cmd_vel/', 'raphael/drive_train/cmd_vel', '/cmd_vel', '/initialpose',
    '/other/move_enable'])
def test_forbidden_topics_are_refused(topic):
    assert is_forbidden_topic(topic)
    with pytest.raises(ForbiddenTopicError):
        check_publish_topic(topic)


@pytest.mark.parametrize('topic', [
    '/raphael/twin/overlay', '/raphael/odom', '/tf_static', '/raphael/lidar/unified_cloud',
    '/raphael/twin/robot_description', '/raphael/cmd_vel_viz'])
def test_display_topics_are_allowed(topic):
    assert not is_forbidden_topic(topic)
    assert check_publish_topic(topic) == topic


def test_launch_remappings_to_command_topics_are_rejected():
    check_remappings([('robot_description', '/raphael/twin/robot_description')])
    with pytest.raises(ForbiddenTopicError):
        check_remappings([('overlay', '/raphael/drive_train/cmd_vel')])


@pytest.fixture
def ros_context():
    import rclpy
    context = rclpy.Context()
    rclpy.init(context=context)
    yield context
    rclpy.shutdown(context=context)


def test_display_only_node_refuses_forbidden_publishers_after_remapping(ros_context):
    from std_msgs.msg import String
    from raphael_lidar_bringup.safety import DisplayOnlyNode
    node = DisplayOnlyNode('guard_test', context=ros_context,
                           cli_args=['--ros-args', '-r', 'harmless:=/raphael/cmd_vel'])
    try:
        node.create_publisher(String, '/raphael/twin/overlay', 1)
        for topic in ('harmless', '/raphael/move_enable', '/raphael/initialpose'):
            with pytest.raises(ForbiddenTopicError):
                node.create_publisher(String, topic, 1)
        published = {name for name, _ in node.get_publisher_names_and_types_by_node(
            'guard_test', '/')}
        assert not published & FORBIDDEN_TOPICS
    finally:
        node.destroy_node()


def test_overlay_node_cannot_be_pointed_at_a_command_topic(ros_context):
    from rclpy.parameter import Parameter
    from raphael_lidar_bringup.twin_overlay import OVERLAY_TOPIC, TwinOverlay
    node = TwinOverlay(node_name='overlay_ok', context=ros_context)
    try:
        assert node.pub.topic_name == OVERLAY_TOPIC
    finally:
        node.destroy_node()
    with pytest.raises(ForbiddenTopicError):
        TwinOverlay(node_name='overlay_bad', context=ros_context, parameter_overrides=[
            Parameter('overlay_topic', value='/raphael/drive_train/cmd_vel')])


def test_live_launch_adds_one_lidar_tf_and_never_sets_the_rmw():
    pytest.importorskip('ament_index_python')
    from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
    try:
        share = Path(get_package_share_directory('raphael_lidar_bringup'))
    except PackageNotFoundError:
        pytest.skip('raphael_lidar_bringup is not installed in this environment')
    launch_file = share / 'launch' / 'raphael_live_twin.launch.py'
    if not launch_file.exists():
        pytest.skip('package not rebuilt yet')
    import importlib.util
    from launch import LaunchContext
    from launch.actions import DeclareLaunchArgument, SetEnvironmentVariable
    from launch_ros.actions import Node

    spec = importlib.util.spec_from_file_location('live_twin_launch', launch_file)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    description = module.generate_launch_description()
    context = LaunchContext()
    for entity in description.entities:
        if isinstance(entity, DeclareLaunchArgument):
            context.launch_configurations[entity.name] = ''.join(
                part.perform(context) for part in entity.default_value)
    context.launch_configurations.update({'use_rviz': 'false', 'imu_frame': 'true',
                                          'fusion': 'true'})
    actions = module.launch_nodes(context)
    assert not any(isinstance(action, SetEnvironmentVariable) for action in actions)
    nodes = [action for action in actions if isinstance(action, Node)]
    static = [node for node in nodes if node.node_executable == 'static_transform_publisher']
    args = [' '.join(str(arg) for arg in node._Node__arguments) for node in static]
    assert sum('--child-frame-id raphael_livox_rf_laser' in a for a in args) == 1
    assert sum('--frame-id raphael_base_link' in a for a in args) == 1
    assert not any('rear' in a for a in args)
    assert any('--child-frame-id livox_frame' in a for a in args)


# --- live extrinsics --------------------------------------------------------

def test_package_live_profile_is_one_shared_lidar_frame():
    parent, frame, xyz, rpy = load_live_mount(PACKAGE / 'config/extrinsics.yaml')
    assert (parent, frame) == ('raphael_base_link', 'raphael_livox_rf_laser')
    # Floor fit 2026-12-10: inverted mount, 0.273 m above the floor. x, y, yaw:
    # hand-eye calibration (raphael_heading_check), front-left corner, 43.5 deg.
    assert xyz == [0.242, 0.155, 0.273]
    assert rpy == pytest.approx([0.0102 - math.pi, -0.0301, 0.7585])
    text = (PACKAGE / 'config/extrinsics.yaml').read_text()
    assert 'raphael_heading_check' in text


def _live(tmp_path, **lidar):
    mount = {'parent': 'raphael_base_link', 'frame': 'raphael_livox_rf_laser',
             'xyz': [0.3, 0.0, 0.15], 'rpy': [0.0, 0.02, 0.1]}
    mount.update(lidar)
    path = tmp_path / 'extrinsics.yaml'
    path.write_text(yaml.safe_dump({'live': {'lidar': mount}}))
    return path


def test_upside_down_adds_pi_roll_and_base_frame_overrides_parent(tmp_path):
    parent, _, _, rpy = load_live_mount(_live(tmp_path, upside_down=True, rpy=[0.05, 0.02, 0.1]),
                                        base_frame='chassis')
    assert parent == 'chassis'
    assert rpy[0] == pytest.approx(0.05 + math.pi - 2 * math.pi)
    assert rpy[1:] == [0.02, 0.1]


@pytest.mark.parametrize('bad', [
    {'xyz': [0.3, 0.0]}, {'rpy': [0, 0, float('nan')]}, {'frame': 'raphael_base_link'},
    {'upside_down': 'yes'}, {'rear': {'frame': 'x'}}])
def test_invalid_live_profiles_are_rejected(tmp_path, bad):
    with pytest.raises(ValueError):
        load_live_mount(_live(tmp_path, **bad))


# --- floor-plane estimator --------------------------------------------------

def _rotation(roll, pitch, yaw):
    cr, sr, cp, sp, cy, sy = (math.cos(roll), math.sin(roll), math.cos(pitch),
                              math.sin(pitch), math.cos(yaw), math.sin(yaw))
    rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
    return rz @ ry @ rx


def _room_in_sensor_frame(height, roll, pitch, yaw=0.4, seed=1):
    """Floor, ceiling at 2.6 m and a wall, seen from a sensor at `height`."""
    rng = np.random.default_rng(seed)
    floor = np.column_stack([rng.uniform(-5, 5, 6000), rng.uniform(-5, 5, 6000),
                             rng.normal(0, 0.005, 6000)])
    ceiling = np.column_stack([rng.uniform(-5, 5, 4000), rng.uniform(-5, 5, 4000),
                               np.full(4000, 2.6)])
    wall = np.column_stack([np.full(3000, 3.0), rng.uniform(-5, 5, 3000), rng.uniform(0, 2.6, 3000)])
    world = np.vstack([floor, ceiling, wall])  # base frame, z up, floor at 0
    rotation = _rotation(roll, pitch, yaw)
    sensor_origin = np.array([0.3, 0.0, height])
    return (world - sensor_origin) @ rotation  # rows: R^T (p - t)


@pytest.mark.parametrize('roll,pitch,upside_down', [
    (0.03, -0.05, False), (math.pi - 0.02, 0.04, True)])
def test_floor_fit_recovers_height_roll_pitch(roll, pitch, upside_down):
    points = prepare_points([_room_in_sensor_frame(0.42, roll, pitch)], max_range=8.0)
    floor = choose_floor(ransac_horizontal_planes(points, threshold=0.02))
    mount = mount_from_floor(floor)
    assert mount.height == pytest.approx(0.42, abs=0.01)
    assert mount.pitch == pytest.approx(pitch, abs=0.01)
    assert mount.upside_down is upside_down
    expected_residual = roll - math.pi if upside_down else roll
    assert mount.roll_residual == pytest.approx(expected_residual, abs=0.01)
    snippet = yaml_snippet(mount)
    assert f'upside_down: {"true" if upside_down else "false"}' in snippet
    assert 'TAPE_YAW' in snippet


# --- cloud decoding ---------------------------------------------------------

def test_livox_mixed_field_cloud_decodes_and_zero_returns_are_dropped():
    fields = [PointField(name=n, offset=o, datatype=t, count=1) for n, o, t in (
        ('x', 0, 7), ('y', 4, 7), ('z', 8, 7), ('intensity', 12, 7),
        ('tag', 16, 2), ('line', 17, 2), ('timestamp', 18, 8))]
    dtype = np.dtype({'names': ['x', 'y', 'z', 'i', 'tag', 'line', 'ts'],
                      'formats': ['<f4'] * 4 + ['u1', 'u1', '<f8'],
                      'offsets': [0, 4, 8, 12, 16, 17, 18], 'itemsize': 26})
    rows = np.zeros(3, dtype=dtype)
    rows['x'], rows['y'], rows['z'] = [1.0, 0.0, np.nan], [2.0, 0.0, 1.0], [3.0, 0.0, 1.0]
    rows['ts'] = 1.7e18
    msg = PointCloud2(height=1, width=3, fields=fields, is_bigendian=False, point_step=26,
                      row_step=78, data=rows.tobytes(), is_dense=False)
    xyz = cloud_xyz(msg)
    assert xyz.tolist() == [[1.0, 2.0, 3.0], [0.0, 0.0, 0.0]]
    assert returns_only(xyz).tolist() == [[1.0, 2.0, 3.0]]
