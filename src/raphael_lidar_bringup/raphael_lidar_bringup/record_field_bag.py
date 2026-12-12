"""Record a stationary survey and summarize the data actually written."""

import argparse
from datetime import datetime, timezone
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import sys

from ament_index_python.packages import get_package_share_directory

from .field_bag import inspect_capture, survey_topics
from .topics import DIAGNOSTICS_TOPIC, FRONT_CLOUD, REAR_CLOUD


def record(command, duration):
    # Forward a single SIGINT so rosbag2 finalizes its metadata and compression.
    with subprocess.Popen(command, start_new_session=True) as recorder:
        def stop(_signal, _frame):
            raise KeyboardInterrupt

        handlers = {sig: signal.signal(sig, stop) for sig in (signal.SIGINT, signal.SIGTERM)}
        try:
            try:
                return recorder.wait(timeout=duration)
            except (KeyboardInterrupt, subprocess.TimeoutExpired):
                for sig in handlers:
                    signal.signal(sig, signal.SIG_IGN)
                recorder.send_signal(signal.SIGINT)
                return recorder.wait()
        finally:
            for sig, previous in handlers.items():
                signal.signal(sig, previous)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output', type=Path, help='New bag directory')
    parser.add_argument('--namespace', default='/raphael', help='Factory robot namespace')
    parser.add_argument('--front-topic', help='Override the front PointCloud2 topic')
    parser.add_argument('--rear-topic', help='Override the rear PointCloud2 topic')
    parser.add_argument('--odom-topic', help='Override the factory Odometry topic')
    parser.add_argument('--diagnostics-topic', default=DIAGNOSTICS_TOPIC)
    parser.add_argument('--duration', type=float, help='Stop after this many seconds')
    args = parser.parse_args(argv)
    if args.duration is not None and (not math.isfinite(args.duration) or args.duration <= 0):
        parser.error('--duration must be positive and finite')
    namespace = '/' + args.namespace.strip('/') if args.namespace.strip('/') else ''
    front = args.front_topic or namespace + FRONT_CLOUD.removeprefix('/raphael')
    rear = args.rear_topic or namespace + REAR_CLOUD.removeprefix('/raphael')
    odom = args.odom_topic or namespace + '/odom'
    try:
        topics = survey_topics(front, rear, odom, args.diagnostics_topic)
    except ValueError as error:
        parser.error(str(error))
    bag = args.output.expanduser().absolute()
    if bag.exists() or bag.is_symlink() or not bag.parent.is_dir():
        parser.error('output must be a new bag directory with an existing parent')

    started = datetime.now(timezone.utc)
    qos = Path(get_package_share_directory('raphael_lidar_bringup')) / 'config' / 'record_qos.yaml'
    command = ['ros2', 'bag', 'record', '--storage', 'sqlite3', '--compression-mode',
               'message', '--compression-format', 'zstd', '--compression-threads', '2',
               '--compression-queue-size', '64', '--qos-profile-overrides-path', str(qos),
               '--output', str(bag), *topics]
    print(f'Recording to {bag}. Press Ctrl+C to finalize the bag.', flush=True)
    try:
        status = record(command, args.duration)
        stopped = datetime.now(timezone.utc)
        if not (bag / 'metadata.yaml').is_file():
            raise RuntimeError(f'recorder exited with status {status} without finalizing metadata')
        summary = inspect_capture(bag, topics)
        sidecar = bag / 'field_metadata.json'
        sidecar.write_text(json.dumps({
            'started_utc': started.isoformat(),
            'stopped_utc': stopped.isoformat(),
            'recorder_exit_code': status,
            'namespace': namespace or '/',
            'storage': 'sqlite3',
            'compression': {'mode': 'message', 'format': 'zstd'},
            'environment': {key: os.getenv(key) for key in
                            ('RMW_IMPLEMENTATION', 'ROS_DOMAIN_ID', 'ROS_LOCALHOST_ONLY')},
            'topics': summary,
        }, indent=2) + '\n', encoding='utf-8')
        print(f'Saved topic, offered QoS and frame metadata to {sidecar}')
    except (OSError, RuntimeError, ValueError) as error:
        print(f'Field capture failed: {error}', file=sys.stderr)
        return 1

    missing = [topic for topic, info in summary.items() if not info['message_count']]
    if missing:
        print('No messages recorded on: ' + ', '.join(missing), file=sys.stderr)
    if status or any(topic in missing for topic in (front, rear)):
        return 1
    if '/tf' in missing and '/tf_static' in missing:
        return 1
    return 0


if __name__ == '__main__':
    sys.exit(main())
