"""Inspect recorded survey inputs and validate the timestamped TF chains."""

from pathlib import Path

from diagnostic_msgs.msg import DiagnosticArray
from nav_msgs.msg import Odometry
from rclpy.duration import Duration
from rclpy.serialization import deserialize_message
from rclpy.time import Time
import rosbag2_py
from sensor_msgs.msg import PointCloud2
from tf2_msgs.msg import TFMessage
from tf2_ros import Buffer, TransformException
import yaml


def survey_topics(front, rear, odom, diagnostics):
    topics = (front, rear, '/tf', '/tf_static', odom, diagnostics)
    if len(set(topics)) != len(topics) or any(
        not topic.startswith('/') or topic == '/' for topic in topics
    ):
        raise ValueError('Survey inputs must be distinct, absolute ROS topic names')
    return dict(zip(topics, (PointCloud2, PointCloud2, TFMessage, TFMessage, Odometry,
                            DiagnosticArray)))


def message_type(message_class):
    return f'{message_class.__module__.split(".")[0]}/msg/{message_class.__name__}'


def read_metadata(bag):
    with (bag / 'metadata.yaml').open() as stream:
        return yaml.safe_load(stream)['rosbag2_bagfile_information']


def read_messages(bag, metadata, topics):
    mode = (metadata.get('compression_mode') or '').lower()
    if mode not in ('', 'none', 'message'):
        raise ValueError('TF inspection supports uncompressed or message-compressed bags')
    reader = (rosbag2_py.SequentialCompressionReader() if mode == 'message'
              else rosbag2_py.SequentialReader())
    reader.open(rosbag2_py.StorageOptions(uri=str(bag), storage_id=metadata['storage_identifier']),
                rosbag2_py.ConverterOptions('', ''))
    recorded_types = {item.name: item.type for item in reader.get_all_topics_and_types()}
    for topic, cls in topics.items():
        if topic in recorded_types and recorded_types[topic] != message_type(cls):
            raise ValueError(f'{topic}: expected {message_type(cls)}, got {recorded_types[topic]}')
    reader.set_filter(rosbag2_py.StorageFilter(topics=list(topics)))
    while reader.has_next():
        topic, data, _ = reader.read_next()
        yield topic, deserialize_message(data, topics[topic])


def inspect_capture(bag, topics):
    metadata = read_metadata(bag)
    recorded = {entry['topic_metadata']['name']: entry
                for entry in metadata['topics_with_message_count']}
    frames = {topic: set() for topic in topics}
    children = {topic: set() for topic in topics}
    for topic, msg in read_messages(bag, metadata, topics):
        messages = msg.transforms if isinstance(msg, TFMessage) else (msg,)
        for item in messages:
            if item.header.frame_id:
                frames[topic].add(item.header.frame_id)
            if getattr(item, 'child_frame_id', ''):
                children[topic].add(item.child_frame_id)

    summary = {}
    for topic, cls in topics.items():
        entry = recorded.get(topic, {})
        offered = entry.get('topic_metadata', {}).get('offered_qos_profiles')
        summary[topic] = {
            'type': message_type(cls),
            'message_count': entry.get('message_count', 0),
            'offered_qos_profiles': (yaml.safe_load(offered) if isinstance(offered, str)
                                     else offered) or [],
            'frame_ids': sorted(frames[topic]),
            'child_frame_ids': sorted(children[topic]),
        }
    return summary


def verify_tf(bag: Path, clouds: tuple, fixed_frame: str, base_frame: str):
    """Require both native sensor chains and report uncovered acquisition timestamps."""
    metadata = read_metadata(bag)
    topics = {topic: PointCloud2 for topic in clouds}
    topics.update({'/tf': TFMessage, '/tf_static': TFMessage})
    samples = {topic: [] for topic in clouds}
    static = []
    dynamic = []
    for topic, msg in read_messages(bag, metadata, topics):
        if topic in samples:
            samples[topic].append((msg.header.frame_id, Time.from_msg(msg.header.stamp)))
        elif topic == '/tf':
            dynamic.extend(msg.transforms)
        else:
            static.extend(msg.transforms)

    # Keep the whole stationary recording in TF2 so lookup uses interpolation
    # and enforces the same timestamp and ancestry rules as the mapper.
    stamps = [Time.from_msg(transform.header.stamp).nanoseconds for transform in dynamic]
    span = max(stamps) - min(stamps) if stamps else 0
    buffer = Buffer(cache_time=Duration(nanoseconds=span + 1_000_000_000))
    for transform in static:
        buffer.set_transform_static(transform, 'field_bag')
    for transform in dynamic:
        buffer.set_transform(transform, 'field_bag')

    result = {}
    for topic, headers in samples.items():
        frames = {frame for frame, _ in headers}
        if len(frames) != 1 or frames.intersection(('', base_frame, fixed_frame)):
            raise ValueError(f'{topic}: expected one native sensor frame, found {sorted(frames)}')
        frame = next(iter(frames))
        valid = 0
        first_error = ''
        for _, stamp in headers:
            try:
                if not stamp.nanoseconds:
                    raise ValueError('missing acquisition timestamp')
                if fixed_frame != base_frame:
                    buffer.lookup_transform(fixed_frame, base_frame, stamp)
                buffer.lookup_transform(base_frame, frame, stamp)
                buffer.lookup_transform(fixed_frame, frame, stamp)
                valid += 1
            except (TransformException, ValueError) as error:
                if not first_error:
                    first_error = str(error)
        if not valid:
            raise ValueError(f'{topic}: no acquisition-time TF from {fixed_frame} through '
                             f'{base_frame} to {frame}: {first_error}')
        result[topic] = (frame, valid, len(headers), first_error)
    if len({entry[0] for entry in result.values()}) != len(clouds):
        raise ValueError('Both LiDAR streams use the same frame ID')
    return result
