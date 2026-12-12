"""View Raphael's scans and CAD model, with optional online SLAM."""

from pathlib import Path

from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.actions import SetEnvironmentVariable, Shutdown
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
import xacro

from raphael_lidar_bringup.extrinsics import validate_extrinsics
from raphael_lidar_bringup.topics import FRONT_CLOUD, REAR_CLOUD


def launch_nodes(context):
    share = Path(get_package_share_directory('raphael_lidar_bringup'))
    demo = IfCondition(LaunchConfiguration('demo')).evaluate(context)
    slam = IfCondition(LaunchConfiguration('slam')).evaluate(context)
    survey = IfCondition(LaunchConfiguration('survey')).evaluate(context)
    scene_mode = LaunchConfiguration('scene_mode').perform(context)
    base = LaunchConfiguration('base_frame').perform(context)
    odom = LaunchConfiguration('odom_frame').perform(context)
    corridor = demo and survey
    survey_frame = 'map' if slam and not corridor else odom
    default_fixed = survey_frame if demo or survey or slam else base
    fixed = LaunchConfiguration('fixed_frame').perform(context) or default_fixed
    clock = {'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)}
    front_topic = LaunchConfiguration('front_cloud_topic').perform(context)
    rear_topic = LaunchConfiguration('rear_cloud_topic').perform(context)
    if front_topic == rear_topic:
        raise ValueError('The front and rear cloud topics must be distinct')
    cloud_remaps = [(FRONT_CLOUD, front_topic), (REAR_CLOUD, rear_topic)]
    mode = LaunchConfiguration('extrinsics_mode').perform(context)
    if mode == 'auto':
        mode = 'demo' if demo else 'factory'
    if demo != (mode == 'demo'):
        raise ValueError('The demo extrinsics profile must be selected only with demo:=true')
    config = LaunchConfiguration('extrinsics_file').perform(context)
    extrinsics = Path(config).expanduser().resolve() if config else share / 'config/extrinsics.yaml'
    if mode != 'factory':
        validate_extrinsics(extrinsics, mode, base)
    description = xacro.process_file(
        str(share / 'urdf' / 'movied.urdf.xacro'),
        mappings={
            'base_frame': base,
            'demo_mounts': str(mode == 'demo').lower(),
            'hardware_mounts': str(mode == 'hardware').lower(),
            'extrinsics_file': str(extrinsics),
            'mesh_xyz': LaunchConfiguration('mesh_xyz').perform(context),
            'mesh_rpy': LaunchConfiguration('mesh_rpy').perform(context),
        },
    ).toxml()

    actions = []
    if demo:
        actions.extend([
            SetEnvironmentVariable('RMW_IMPLEMENTATION', 'rmw_fastrtps_cpp'),
            SetEnvironmentVariable('ROS_LOCALHOST_ONLY', '1'),
            SetEnvironmentVariable('ROS_DOMAIN_ID', LaunchConfiguration('ros_domain_id')),
            Node(
                package='raphael_lidar_bringup',
                executable='raphael_scan_demo',
                parameters=[clock, {'base_frame': base, 'odom_frame': odom,
                                    'robot_description': description, 'corridor': corridor,
                                    'scene_mode': scene_mode}],
                remappings=cloud_remaps,
                output='screen',
                # Without the simulator the demo shows nothing: stop the whole launch.
                on_exit=Shutdown(reason='raphael_scan_demo exited'),
            ),
        ])
    if slam:
        try:
            slam_share = Path(get_package_share_directory('slam_toolbox'))
        except PackageNotFoundError as error:
            raise RuntimeError(
                'slam:=true requires SLAM Toolbox. Install ros-humble-slam-toolbox.'
            ) from error
        actions.append(Node(
            package='slam_toolbox',
            executable='async_slam_toolbox_node',
            name='slam_toolbox',
            parameters=[
                str(slam_share / 'config' / 'mapper_params_online_async.yaml'),
                {
                    'base_frame': base,
                    'odom_frame': odom,
                    'map_frame': 'map',
                    'mode': 'mapping',
                    'min_laser_range': 0.35,
                    'scan_topic': ParameterValue(LaunchConfiguration('slam_scan_topic'), value_type=str),
                },
                clock,
            ],
            output='screen',
        ))

    if survey:
        actions.extend([
            Node(
                package='raphael_lidar_bringup',
                executable='raphael_survey_mapper',
                parameters=[clock, {
                    'fixed_frame': survey_frame,
                    'base_frame': base,
                    'offline_corridor': corridor,
                    'scene_mode': scene_mode,
                    'output_dir': ParameterValue(LaunchConfiguration('survey_output'), value_type=str),
                    'extent_m': ParameterValue(LaunchConfiguration('survey_extent'), value_type=float),
                    'grid_resolution': ParameterValue(LaunchConfiguration('grid_resolution'), value_type=float),
                    'voxel_min_hits': ParameterValue(LaunchConfiguration('voxel_min_hits'), value_type=int),
                    'voxel_window_s': ParameterValue(LaunchConfiguration('voxel_window_s'), value_type=float),
                    'voxel_limit': ParameterValue(LaunchConfiguration('voxel_limit'), value_type=int),
                }],
                remappings=cloud_remaps,
                output='screen',
            ),
            Node(
                package='raphael_lidar_bringup',
                executable='raphael_survey_report',
                parameters=[clock, {
                    'offline_corridor': corridor,
                    'scene_mode': scene_mode,
                }],
                output='screen',
            ),
        ])

    rviz_config = 'survey.rviz' if survey else 'raphael.rviz'
    actions.extend([
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(share / 'launch' / 'raphael_dual_laserscan.launch.py')),
            launch_arguments={
                'use_sim_time': LaunchConfiguration('use_sim_time'),
                'front_cloud_topic': front_topic,
                'rear_cloud_topic': rear_topic,
            }.items(),
            condition=IfCondition(LaunchConfiguration('convert_clouds')),
        ),
        Node(
            package='raphael_lidar_bringup',
            executable='raphael_lidar_fusion',
            parameters=[clock, {
                'base_frame': base,
                'front_cloud_topic': front_topic,
                'rear_cloud_topic': rear_topic,
            }],
            output='screen',
        ),
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='raphael_cad_publisher',
            parameters=[clock, {'robot_description': description}],
            remappings=[('robot_description', '/raphael/visual_description')],
            output='screen',
        ),
        Node(
            package='rviz2',
            executable='rviz2',
            arguments=['-d', str(share / 'config' / rviz_config), '-f', fixed],
            parameters=[clock],
            condition=IfCondition(LaunchConfiguration('use_rviz')),
            output='screen',
        ),
    ])
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('demo', default_value='false',
                              description='Continuous offline facility simulation, or legacy corridor'),
        DeclareLaunchArgument('scene_mode', default_value='facility',
                              choices=['facility', 'corridor'],
                              description='Demo map geometry: complex multi-zone facility or legacy corridor'),
        DeclareLaunchArgument('ros_domain_id', default_value='87',
                              description='ROS domain for demo:=true. Use a different value per concurrent demo'),
        DeclareLaunchArgument('slam', default_value='false', description='Compute an occupancy map'),
        DeclareLaunchArgument('survey', default_value='false',
                              description='Show the dual-LiDAR 2D grid, 3D cloud and coverage'),
        DeclareLaunchArgument('survey_extent', default_value='60.0',
                              description='Side length of the survey area in metres, centred at the origin'),
        DeclareLaunchArgument('grid_resolution', default_value='0.05',
                              description='2D occupancy grid cell size in metres'),
        DeclareLaunchArgument('survey_output', default_value='~/raphael_surveys',
                              description='Directory for completed corridor runs and saved snapshots'),
        DeclareLaunchArgument('rviz', default_value='true', description='Legacy RViz flag'),
        DeclareLaunchArgument('use_rviz', default_value=LaunchConfiguration('rviz'),
                              description='Open RViz2. Set false for headless operation'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('front_cloud_topic', default_value=FRONT_CLOUD),
        DeclareLaunchArgument('rear_cloud_topic', default_value=REAR_CLOUD),
        DeclareLaunchArgument('extrinsics_mode', default_value='auto',
                              choices=['auto', 'demo', 'factory', 'hardware'],
                              description='Use estimated demo mounts, factory TF, or calibrated hardware mounts'),
        DeclareLaunchArgument('extrinsics_file', default_value='',
                              description='Calibration YAML. Empty uses the installed extrinsics.yaml'),
        DeclareLaunchArgument('voxel_min_hits', default_value='1',
                              description='Distinct cloud stamps needed per voxel. One retains surveyed voxels'),
        DeclareLaunchArgument('voxel_window_s', default_value='5.0',
                              description='Acquisition-time hit window when voxel_min_hits exceeds one'),
        DeclareLaunchArgument('voxel_limit', default_value='400000',
                              description='Maximum 8 cm voxels kept in the survey cloud'),
        DeclareLaunchArgument('convert_clouds', default_value='true',
                              description='Start the converters if they are not already running'),
        DeclareLaunchArgument('base_frame', default_value='base_link',
                              description='Model anchor and robot base used by SLAM'),
        DeclareLaunchArgument('odom_frame', default_value='odom',
                              description='Odometry TF frame used for mapping'),
        DeclareLaunchArgument('fixed_frame', default_value='',
                              description='Override the fixed frame used by RViz'),
        DeclareLaunchArgument('slam_scan_topic', default_value='/raphael/scan_57',
                              description='Single scan input for SLAM Toolbox'),
        DeclareLaunchArgument('mesh_xyz', default_value='0 0 0.18',
                              description='CAD translation in the base frame, in metres'),
        DeclareLaunchArgument('mesh_rpy', default_value='1.57079633 0 1.57079633',
                              description='CAD roll, pitch and yaw in radians'),
        OpaqueFunction(function=launch_nodes),
    ])
