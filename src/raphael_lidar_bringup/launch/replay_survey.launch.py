"""Verify and replay a stationary survey bag on an isolated local ROS graph."""

import math
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, LogInfo,
    OpaqueFunction, SetEnvironmentVariable,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

from raphael_lidar_bringup.field_bag import message_type, read_metadata, survey_topics, verify_tf
from raphael_lidar_bringup.topics import DIAGNOSTICS_TOPIC, FRONT_CLOUD, ODOM_TOPIC, REAR_CLOUD


def player_exited(event, context):
    if context.is_shutdown:
        return []
    if event.returncode:
        raise RuntimeError(f'ros2 bag play exited with status {event.returncode}')
    return [LogInfo(msg='Playback finished. Survey outputs remain available until Ctrl+C.')]


def replay(context):
    def argument(name):
        return LaunchConfiguration(name).perform(context)

    bag = Path(argument('bag')).expanduser().resolve()
    front, rear = argument('front_cloud_topic'), argument('rear_cloud_topic')
    odom_frame, base_frame = argument('odom_frame'), argument('base_frame')
    domain = int(argument('domain_id'))
    rate = float(argument('rate'))
    if not 0 <= domain <= 232 or not math.isfinite(rate) or rate <= 0:
        raise ValueError('Replay requires a domain_id from 0 to 232 and a positive finite rate')
    topics = survey_topics(front, rear, argument('odom_topic'), argument('diagnostics_topic'))
    try:
        metadata = read_metadata(bag)
        chains = verify_tf(bag, (front, rear), odom_frame, base_frame)
    except (OSError, RuntimeError, ValueError) as error:
        raise RuntimeError(f'Replay TF preflight failed for {bag}: {error}') from error
    available = {entry['topic_metadata']['name']: entry['topic_metadata']['type']
                 for entry in metadata['topics_with_message_count'] if entry['message_count']}
    play_topics = [name for name, cls in topics.items() if available.get(name) == message_type(cls)]

    share = Path(get_package_share_directory('raphael_lidar_bringup'))
    checks = [
        LogInfo(msg=f'{topic}: {odom_frame} -> {base_frame} -> {frame}, '
                    f'TF valid at {valid}/{total} acquisition timestamps'
                    + (f'. Uncovered samples will be skipped. First gap: {error}' if error else ''))
        for topic, (frame, valid, total, error) in chains.items()
    ]
    return [
        *checks,
        SetEnvironmentVariable('RMW_IMPLEMENTATION', 'rmw_fastrtps_cpp'),
        SetEnvironmentVariable('ROS_LOCALHOST_ONLY', '1'),
        SetEnvironmentVariable('ROS_DOMAIN_ID', str(domain)),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(share / 'launch' / 'raphael_rviz.launch.py')),
            launch_arguments={
                'demo': 'false',
                'slam': 'false',
                'survey': 'true',
                'convert_clouds': 'true',
                'use_sim_time': 'true',
                'use_rviz': LaunchConfiguration('use_rviz'),
                'front_cloud_topic': front,
                'rear_cloud_topic': rear,
                'odom_frame': odom_frame,
                'base_frame': base_frame,
                'survey_output': LaunchConfiguration('survey_output'),
                'voxel_min_hits': LaunchConfiguration('voxel_min_hits'),
                'voxel_window_s': LaunchConfiguration('voxel_window_s'),
            }.items(),
        ),
        ExecuteProcess(
            cmd=['ros2', 'bag', 'play', str(bag), '--clock', '--rate', str(rate),
                 '--delay', '2', '--disable-keyboard-controls', '--wait-for-all-acked', '1000',
                 '--qos-profile-overrides-path', str(share / 'config' / 'replay_qos.yaml'),
                 '--topics', *play_topics],
            output='screen',
            on_exit=player_exited,
        ),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('bag', description='Path to a rosbag2 directory'),
        DeclareLaunchArgument('front_cloud_topic', default_value=FRONT_CLOUD),
        DeclareLaunchArgument('rear_cloud_topic', default_value=REAR_CLOUD),
        DeclareLaunchArgument('odom_topic', default_value=ODOM_TOPIC),
        DeclareLaunchArgument('diagnostics_topic', default_value=DIAGNOSTICS_TOPIC),
        DeclareLaunchArgument('odom_frame', default_value='odom'),
        DeclareLaunchArgument('base_frame', default_value='base_link'),
        DeclareLaunchArgument('domain_id', default_value='89', description='Local replay ROS domain'),
        DeclareLaunchArgument('rate', default_value='1.0'),
        DeclareLaunchArgument('use_rviz', default_value='false'),
        DeclareLaunchArgument('survey_output', default_value='~/raphael_surveys'),
        DeclareLaunchArgument('voxel_min_hits', default_value='1'),
        DeclareLaunchArgument('voxel_window_s', default_value='5.0'),
        OpaqueFunction(function=replay),
    ])
