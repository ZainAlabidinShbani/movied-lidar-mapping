"""Live digital twin of Raphael in RViz (display-only).

Shows the CAD model on the robot's own raphael_odom -> raphael_base_link TF,
both Livox clouds, the odometry trail and a battery/speed overlay. By default
it also fuses both clouds with the robot's own body cropped out (fusion) and
detects objects in the result (detect); parameters in config/live_perception.yaml.
With mapping:=true, slam_toolbox (namespace /raphael/twin, frame
raphael_twin_map) builds a 2D map from the fused scan while the robot is
driven, and raphael_twin_mapper adds the 3D map and saves both to map_output.

The robot publishes both clouds in raphael_livox_rf_laser, so this launch adds
exactly one static transform, raphael_base_link -> raphael_livox_rf_laser, from
the `live` profile of config/extrinsics.yaml. It never sets the RMW: Zenoh
comes from the shell. Nothing started here may publish on a robot command
topic (see raphael_lidar_bringup.safety).
"""

import os
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import xacro

from raphael_lidar_bringup.extrinsics import load_live_mount
from raphael_lidar_bringup.safety import check_publish_topic, check_remappings
from raphael_lidar_bringup.topics import FRONT_CLOUD, REAR_CLOUD, UNIFIED_CLOUD, UNIFIED_SCAN
from raphael_lidar_bringup.object_detector import (
    MARKERS_TOPIC, OBJECTS_TOPIC, OBSTACLE_POINTS_TOPIC)
from raphael_lidar_bringup.twin_overlay import OVERLAY_TOPIC
from raphael_lidar_bringup.twin_mapper import MAP_CLOUD_TOPIC, MAP_PATH_TOPIC, PASSAGES_TOPIC


DESCRIPTION_TOPIC = '/raphael/twin/robot_description'
MAP_FRAME = 'raphael_twin_map'
MAP_TOPIC = '/raphael/twin/map'
SLAM_NAMESPACE = '/raphael/twin'


def guarded(node_kwargs, outputs=()):
    """Build a Node after checking its remappings and declared output topics."""
    check_remappings(node_kwargs.get('remappings', []))
    for topic in outputs:
        check_publish_topic(topic)
    return Node(**node_kwargs)


def launch_nodes(context):
    share = Path(get_package_share_directory('raphael_lidar_bringup'))
    arg = lambda name: LaunchConfiguration(name).perform(context)  # noqa: E731
    base = arg('base_frame')
    odom = arg('odom_frame')
    front_topic, rear_topic = arg('front_cloud_topic'), arg('rear_cloud_topic')
    if front_topic == rear_topic:
        raise ValueError('The front and rear cloud topics must be distinct')
    config = arg('extrinsics_file')
    extrinsics = Path(config).expanduser().resolve() if config else share / 'config/extrinsics.yaml'
    parent, lidar_frame, xyz, rpy = load_live_mount(extrinsics, base_frame=base)

    # Factory mode: the xacro adds no sensor links; the LiDAR TF comes from `live`.
    description = xacro.process_file(
        str(share / 'urdf' / 'movied.urdf.xacro'),
        mappings={
            'base_frame': base,
            'demo_mounts': 'false',
            'hardware_mounts': 'false',
            'mesh_xyz': arg('mesh_xyz'),
            'mesh_rpy': arg('mesh_rpy'),
        },
    ).toxml()

    def static_tf(name, xyz_, rpy_, frame_id, child):
        return guarded(dict(
            package='tf2_ros',
            executable='static_transform_publisher',
            name=name,
            arguments=['--x', str(xyz_[0]), '--y', str(xyz_[1]), '--z', str(xyz_[2]),
                       '--roll', str(rpy_[0]), '--pitch', str(rpy_[1]), '--yaw', str(rpy_[2]),
                       '--frame-id', frame_id, '--child-frame-id', child],
            output='screen',
        ), outputs=['/tf_static'])

    actions = [
        LogInfo(msg=f'Live twin: {parent} -> {lidar_frame} xyz={xyz} rpy={[round(v, 4) for v in rpy]} '
                    f'from {extrinsics}'),
        guarded(dict(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='raphael_twin_cad_publisher',
            parameters=[{'robot_description': description}],
            remappings=[('robot_description', DESCRIPTION_TOPIC)],
            output='screen',
        ), outputs=[DESCRIPTION_TOPIC, '/tf', '/tf_static']),
        static_tf('raphael_twin_lidar_tf', xyz, rpy, parent, lidar_frame),
        guarded(dict(
            package='raphael_lidar_bringup',
            executable='raphael_twin_overlay',
            parameters=[{'base_frame': base, 'overlay_topic': OVERLAY_TOPIC}],
            output='screen',
        ), outputs=[OVERLAY_TOPIC]),
    ]
    if os.environ.get('RMW_IMPLEMENTATION') != 'rmw_zenoh_cpp':
        actions.insert(0, LogInfo(msg='WARNING: RMW_IMPLEMENTATION is not rmw_zenoh_cpp; '
                                      'the robot graph will probably not be visible.'))
    if IfCondition(LaunchConfiguration('imu_frame')).evaluate(context):
        # TODO: identity placeholder. Replace with the measured IMU -> LiDAR extrinsic.
        actions.append(static_tf('raphael_twin_imu_tf', (0, 0, 0), (0, 0, 0),
                                 lidar_frame, 'livox_frame'))
    perception = arg('perception_file')
    perception = (str(Path(perception).expanduser().resolve()) if perception
                  else str(share / 'config' / 'live_perception.yaml'))
    fusion = IfCondition(LaunchConfiguration('fusion')).evaluate(context)
    detect = IfCondition(LaunchConfiguration('detect')).evaluate(context)
    if detect and not fusion:
        raise ValueError('detect:=true needs fusion:=true (it uses the body-filtered cloud)')
    mapping = IfCondition(LaunchConfiguration('mapping')).evaluate(context)
    if mapping and not fusion:
        raise ValueError('mapping:=true needs fusion:=true (it uses the fused scan and cloud)')
    if fusion:
        # Base-frame mode: each cloud goes through TF into base, then the robot's
        # own body is cropped out (self_filter_* in the perception file).
        actions.append(guarded(dict(
            package='raphael_lidar_bringup',
            executable='raphael_lidar_fusion',
            parameters=[perception, {
                'shared_frame': False, 'base_frame': base,
                'front_cloud_topic': front_topic, 'rear_cloud_topic': rear_topic,
                'output_cloud_topic': UNIFIED_CLOUD}],
            output='screen',
        ), outputs=[UNIFIED_CLOUD, '/raphael/scan_unified']))
    if detect:
        actions.append(guarded(dict(
            package='raphael_lidar_bringup',
            executable='raphael_object_detector',
            parameters=[perception, {'fixed_frame': odom, 'base_frame': base,
                                     'input_topic': UNIFIED_CLOUD}],
            output='screen',
        ), outputs=[OBJECTS_TOPIC, MARKERS_TOPIC, OBSTACLE_POINTS_TOPIC]))
    if mapping:
        # Own namespace and map frame: never shares a name with a map or
        # localization on the robot. It publishes MAP_FRAME -> odom on /tf.
        actions.append(guarded(dict(
            package='slam_toolbox',
            executable='async_slam_toolbox_node',
            name='slam_toolbox',
            namespace=SLAM_NAMESPACE,
            parameters=[str(share / 'config' / 'live_mapping.yaml'), {
                'odom_frame': odom, 'map_frame': MAP_FRAME, 'base_frame': base,
                'scan_topic': UNIFIED_SCAN, 'map_name': MAP_TOPIC}],
            output='screen',
        ), outputs=[MAP_TOPIC, MAP_TOPIC + '_metadata', '/tf', f'{SLAM_NAMESPACE}/pose']))
        actions.append(guarded(dict(
            package='raphael_lidar_bringup',
            executable='raphael_twin_mapper',
            parameters=[{'map_frame': MAP_FRAME, 'base_frame': base, 'map_topic': MAP_TOPIC,
                         'input_topic': UNIFIED_CLOUD, 'output_dir': arg('map_output'),
                         'serialize_service': f'{SLAM_NAMESPACE}/slam_toolbox/serialize_map'}],
            output='screen',
        ), outputs=[MAP_CLOUD_TOPIC, MAP_PATH_TOPIC, PASSAGES_TOPIC]))
    if IfCondition(LaunchConfiguration('use_rviz')).evaluate(context):
        actions.append(guarded(dict(
            package='rviz2',
            executable='rviz2',
            arguments=['-d', str(share / 'rviz' / 'raphael_live.rviz'),
                       '-f', MAP_FRAME if mapping else odom],
            output='screen',
        )))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('use_rviz', default_value='true',
                              description='Open RViz2. Set false for headless checks'),
        DeclareLaunchArgument('base_frame', default_value='raphael_base_link'),
        DeclareLaunchArgument('odom_frame', default_value='raphael_odom',
                              description='RViz fixed frame'),
        DeclareLaunchArgument('extrinsics_file', default_value='',
                              description='YAML with a live.lidar mount (default: package config)'),
        DeclareLaunchArgument('imu_frame', default_value='false',
                              description='Publish an identity (TODO) TF lidar -> livox_frame'),
        DeclareLaunchArgument('fusion', default_value='true',
                              description='Fuse both clouds in base frame with the robot body '
                                          'cropped out: /raphael/lidar/unified_cloud'),
        DeclareLaunchArgument('detect', default_value='true',
                              description='Detect objects in the fused cloud (needs fusion)'),
        DeclareLaunchArgument('mapping', default_value='false',
                              description='Build a map while the robot is driven (slam_toolbox '
                                          '+ 3D map) and save it to map_output'),
        DeclareLaunchArgument('map_output', default_value='~/raphael_maps',
                              description='Folder for saved maps (one map_<UTC time> per run)'),
        DeclareLaunchArgument('perception_file', default_value='',
                              description='Fusion/detector parameters '
                                          '(default: config/live_perception.yaml)'),
        DeclareLaunchArgument('front_cloud_topic', default_value=FRONT_CLOUD),
        DeclareLaunchArgument('rear_cloud_topic', default_value=REAR_CLOUD),
        DeclareLaunchArgument('mesh_xyz', default_value='0 0 0.18'),
        DeclareLaunchArgument('mesh_rpy', default_value='1.57079633 0 1.57079633'),
        OpaqueFunction(function=launch_nodes),
    ])
