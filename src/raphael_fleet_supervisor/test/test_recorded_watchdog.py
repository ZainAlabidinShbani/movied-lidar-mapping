"""A deterministic bag fixture for the read-only ROS watchdog."""

from pathlib import Path

import rclpy
import rosbag2_py
from rclpy.lifecycle import TransitionCallbackReturn
from rclpy.parameter import Parameter
from rclpy.serialization import deserialize_message, serialize_message
from rclpy.time import Time
from sensor_msgs.msg import BatteryState, PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Bool, Header

from raphael_fleet_supervisor.policy import BatteryDecision
from raphael_fleet_supervisor.watchdog import FleetWatchdog


TOPICS = {
    '/raphael/livox/lidar_192_168_24_57': ('sensor_msgs/msg/PointCloud2', PointCloud2, 'front'),
    '/raphael/livox/lidar_192_168_24_58': ('sensor_msgs/msg/PointCloud2', PointCloud2, 'rear'),
    '/raphael/battery_state': ('sensor_msgs/msg/BatteryState', BatteryState, 'battery'),
    '/raphael/dock/contact': ('std_msgs/msg/Bool', Bool, 'contact'),
}


def write_fixture(path: Path):
    writer = rosbag2_py.SequentialWriter()
    writer.open(rosbag2_py.StorageOptions(uri=str(path), storage_id='sqlite3'),
                rosbag2_py.ConverterOptions('', ''))
    for topic, (type_name, _, _) in TOPICS.items():
        writer.create_topic(rosbag2_py.TopicMetadata(
            name=topic, type=type_name, serialization_format='cdr'))
    for index in range(10):
        timestamp = (10 + index) * 10**8
        stamp = Time(nanoseconds=timestamp).to_msg()
        for topic, (_, _, stream) in TOPICS.items():
            if stream == 'rear' and index > 2:
                continue
            if stream == 'battery':
                msg = BatteryState(header=Header(stamp=stamp), percentage=0.65, current=-0.5)
            elif stream == 'contact':
                msg = Bool(data=False)
            else:
                points = [(2.0, -0.5, 0.6)]
                if stream == 'front':
                    # A moving return crosses the front field of view.
                    points.append((1.0, -0.45 + index * 0.1, 0.8))
                msg = point_cloud2.create_cloud_xyz32(
                    Header(stamp=stamp, frame_id=f'livox_{stream}_frame'), points)
            writer.write(topic, serialize_message(msg), timestamp)


def replay(path):
    watchdog = FleetWatchdog()
    try:
        assert watchdog.set_parameters([Parameter('use_sim_time', value=True)])[0].successful
        assert watchdog.trigger_configure() == TransitionCallbackReturn.SUCCESS
        assert watchdog.trigger_activate() == TransitionCallbackReturn.SUCCESS
        assert '/raphael/cmd_vel' not in {name for name, _ in watchdog.get_topic_names_and_types()}

        reader = rosbag2_py.SequentialReader()
        reader.open(rosbag2_py.StorageOptions(uri=str(path), storage_id='sqlite3'),
                    rosbag2_py.ConverterOptions('', ''))
        trace = []
        last_timestamp = None
        while reader.has_next():
            topic, data, timestamp = reader.read_next()
            if last_timestamp is not None and timestamp != last_timestamp:
                watchdog.tick()
                trace.append(watchdog.decision)
            watchdog.get_clock().set_ros_time_override(Time(nanoseconds=timestamp))
            _, msg_type, callback = TOPICS[topic]
            getattr(watchdog, callback)(deserialize_message(data, msg_type))
            last_timestamp = timestamp
        watchdog.tick()
        trace.append(watchdog.decision)

        assert watchdog.trigger_deactivate() == TransitionCallbackReturn.SUCCESS
        assert watchdog.trigger_cleanup() == TransitionCallbackReturn.SUCCESS
        return trace
    finally:
        watchdog.destroy_node()


def test_bag_replay_is_repeatable_and_inhibits_on_frozen_lidar(tmp_path):
    path = tmp_path / 'clutter_fixture'
    write_fixture(path)
    rclpy.init()
    try:
        traces = [replay(path) for _ in range(3)]
    finally:
        rclpy.shutdown()
    assert traces[0] == traces[1] == traces[2]
    assert traces[0][0] == BatteryDecision.SURVEY
    assert traces[0][-1] == BatteryDecision.HOLD
