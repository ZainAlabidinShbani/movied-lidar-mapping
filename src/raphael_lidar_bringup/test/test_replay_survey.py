"""Exercise a short bag through the installed replay launch on localhost."""

import csv
import json
import os
from pathlib import Path
import signal
import subprocess
import time

from builtin_interfaces.msg import Time
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import OccupancyGrid
import pytest
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.serialization import serialize_message
from rcl_interfaces.srv import GetParameters
import rosbag2_py
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Header
from std_srvs.srv import Trigger
from tf2_msgs.msg import TFMessage

from raphael_lidar_bringup.field_bag import verify_tf


CLOUDS = ('/m0/front_points', '/m0/rear_points')
FRAMES = ('m0_front', 'm0_rear')


def transform(parent, child, stamp, x=0.0):
    msg = TransformStamped(header=Header(frame_id=parent, stamp=stamp), child_frame_id=child)
    msg.transform.translation.x = x
    msg.transform.rotation.w = 1.0
    return msg


def make_bag(path, *, rear_tf=True):
    writer = rosbag2_py.SequentialWriter()
    writer.open(rosbag2_py.StorageOptions(uri=str(path), storage_id='sqlite3'),
                rosbag2_py.ConverterOptions('', ''))
    for topic, kind in [
        *[(topic, 'sensor_msgs/msg/PointCloud2') for topic in CLOUDS],
        ('/tf', 'tf2_msgs/msg/TFMessage'),
        ('/tf_static', 'tf2_msgs/msg/TFMessage'),
    ]:
        writer.create_topic(rosbag2_py.TopicMetadata(
            name=topic, type=kind, serialization_format='cdr'))
    static = [transform('m0_base', FRAMES[0], Time(), 0.3)]
    if rear_tf:
        static.append(transform('m0_base', FRAMES[1], Time(), -0.3))
    writer.write('/tf_static', serialize_message(TFMessage(transforms=static)), 10**9)
    for step in range(10):
        receive_ns = 10**9 + step * 75_000_000
        stamp = Time(sec=1, nanosec=step * 75_000_000)
        tf = transform('m0_odom', 'm0_base', stamp)
        writer.write('/tf', serialize_message(TFMessage(transforms=[tf])), receive_ns + 1)
        for topic, frame, x in zip(CLOUDS, FRAMES, (2.0, -2.0)):
            cloud = point_cloud2.create_cloud_xyz32(Header(stamp=stamp, frame_id=frame),
                                                   [(x, 0.0, 0.3), (x, 0.5, 0.3)])
            writer.write(topic, serialize_message(cloud), receive_ns + 2)


def test_preflight_rejects_missing_sensor_tf(tmp_path):
    bag = tmp_path / 'missing_rear_tf'
    make_bag(bag, rear_tf=False)
    with pytest.raises(ValueError, match='/m0/rear_points: no acquisition-time TF'):
        verify_tf(bag, CLOUDS, 'm0_odom', 'm0_base')


def test_replay_clock_remaps_and_publishes_map(tmp_path, monkeypatch):
    bag = tmp_path / 'valid'
    make_bag(bag)
    assert {result[1:3] for result in verify_tf(bag, CLOUDS, 'm0_odom', 'm0_base').values()} == {
        (10, 10)
    }

    domain = os.environ.get('RAPHAEL_TEST_REPLAY_DOMAIN', '105')
    monkeypatch.setenv('RMW_IMPLEMENTATION', 'rmw_fastrtps_cpp')
    monkeypatch.setenv('ROS_LOCALHOST_ONLY', '1')
    monkeypatch.setenv('ROS_DOMAIN_ID', domain)
    ctx = rclpy.Context()
    rclpy.init(context=ctx)
    executor = SingleThreadedExecutor(context=ctx)
    probe = rclpy.create_node('m0_replay_probe', context=ctx)
    maps = []
    probe.create_subscription(
        OccupancyGrid, '/raphael/survey/occupancy', maps.append,
        QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    node_names = ('livox_57_to_scan', 'livox_58_to_scan', 'raphael_survey_mapper',
                  'raphael_survey_report', 'raphael_cad_publisher')
    clients = [probe.create_client(GetParameters, f'/{name}/get_parameters')
               for name in node_names]
    log_path = tmp_path / 'replay.log'
    save = probe.create_client(Trigger, '/raphael/survey/save')
    try:
        with log_path.open('w') as log:
            player = subprocess.Popen(
                ['ros2', 'launch', 'raphael_lidar_bringup', 'replay_survey.launch.py',
                 f'bag:={bag}', f'domain_id:={domain}', 'use_rviz:=false',
                 f'front_cloud_topic:={CLOUDS[0]}', f'rear_cloud_topic:={CLOUDS[1]}',
                 'base_frame:=m0_base', 'odom_frame:=m0_odom',
                 f'survey_output:={tmp_path / "exports"}'],
                stdout=log, stderr=subprocess.STDOUT, start_new_session=True,
                env={**os.environ, 'ROS_LOG_DIR': str(tmp_path / 'ros')},
            )
            try:
                deadline = time.monotonic() + 20
                while time.monotonic() < deadline and player.poll() is None:
                    if (maps and maps[-1].header.stamp.nanosec == 675_000_000
                            and all(client.service_is_ready() for client in clients)
                            and 'Playback finished' in log_path.read_text()):
                        break
                    rclpy.spin_once(probe, executor=executor, timeout_sec=0.1)
                assert maps, log_path.read_text()
                grid = maps[-1]
                assert grid.header.frame_id == 'm0_odom'
                assert (grid.header.stamp.sec, grid.header.stamp.nanosec) == (1, 675_000_000)
                assert {-1, 0, 100}.issubset(grid.data)
                assert grid.info.origin.position.x < -2 and grid.info.width > 40
                assert 'rviz2' not in probe.get_node_names()
                for index, (name, client) in enumerate(zip(node_names, clients)):
                    converter = index < len(CLOUDS)
                    parameters = ['use_sim_time', 'target_frame'] if converter else ['use_sim_time']
                    future = client.call_async(GetParameters.Request(names=parameters))
                    rclpy.spin_until_future_complete(probe, future, executor=executor, timeout_sec=3)
                    values = future.result().values
                    assert values[0].bool_value, name
                    if converter:
                        assert values[1].string_value == '', name
                        subscriptions = probe.get_subscriber_names_and_types_by_node(name, '/')
                        assert CLOUDS[index] in dict(subscriptions)
                snapshots = []
                for _ in range(2):
                    future = save.call_async(Trigger.Request())
                    rclpy.spin_until_future_complete(probe, future, executor=executor, timeout_sec=5)
                    result = future.result()
                    assert result is not None, log_path.read_text()
                    assert result.success, result.message
                    snapshots.append(Path(result.message))
                first, second = snapshots
                assert {file.name: file.read_bytes() for file in first.iterdir()} == {
                    file.name: file.read_bytes() for file in second.iterdir()}
                meta = json.loads((first / 'snapshot.json').read_text())
                assert meta['map_revision'] > 0
                assert meta['stamp_ns'] == 1_675_000_000
                assert meta['frame_id'] == 'm0_odom'
                assert meta['voxel_point_count'] == 4
                with (first / 'trajectory.csv').open() as stream:
                    poses = list(csv.DictReader(stream))
                assert len(poses) == meta['trajectory_pose_count'] == 10
                assert {pose['child_frame'] for pose in poses} == {'m0_base'}
                assert int(poses[-1]['stamp_ns']) == meta['stamp_ns']
            finally:
                if player.poll() is None:
                    player.send_signal(signal.SIGINT)
                    try:
                        player.wait(timeout=10)
                    except subprocess.TimeoutExpired:
                        os.killpg(player.pid, signal.SIGKILL)
                        player.wait()
    finally:
        executor.shutdown()
        probe.destroy_node()
        rclpy.try_shutdown(context=ctx)
