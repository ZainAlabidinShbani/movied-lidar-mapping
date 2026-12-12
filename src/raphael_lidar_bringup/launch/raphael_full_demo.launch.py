"""Launch the complete Raphael facility demo with one command.

Starts the continuous facility simulation, both LiDAR scan converters, the
dual-LiDAR fusion node, the survey mapper/report pipeline, the CAD model and
RViz. The node graph lives in raphael_rviz.launch.py; this file fixes the
full-demo defaults and exposes the useful overrides.
"""

from pathlib import Path

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    SetEnvironmentVariable,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from ament_index_python.packages import get_package_share_directory

from raphael_lidar_bringup.topics import FRONT_CLOUD, REAR_CLOUD


def generate_launch_description():
    share = Path(get_package_share_directory('raphael_lidar_bringup'))
    default_output = Path.cwd() / 'survey_runs' / 'demo'

    # The VS Code Snap sets GSETTINGS_SCHEMA_DIR to a bundle whose schema is
    # missing the key RViz' Qt theme queries, which aborts RViz at startup.
    # Pointing children at the system schemas avoids that crash.
    actions = []
    system_schemas = Path('/usr/share/glib-2.0/schemas')
    if system_schemas.is_dir():
        actions.append(
            SetEnvironmentVariable('GSETTINGS_SCHEMA_DIR', str(system_schemas))
        )

    actions.extend([
        DeclareLaunchArgument(
            'scene_mode', default_value='facility',
            choices=['facility', 'corridor'],
            description='Demo geometry: full facility or legacy corridor',
        ),
        DeclareLaunchArgument(
            'ros_domain_id', default_value='87',
            description='ROS domain for the demo graph; change it to run two demos at once',
        ),
        DeclareLaunchArgument(
            'use_rviz', default_value='true',
            description='Open RViz2. Set false for a headless run',
        ),
        DeclareLaunchArgument(
            'survey_output', default_value=str(default_output),
            description='Directory for the completed survey snapshot',
        ),
        DeclareLaunchArgument(
            'survey_extent', default_value='60.0',
            description='Side length of the survey area in metres',
        ),
        DeclareLaunchArgument(
            'grid_resolution', default_value='0.05',
            description='2D occupancy grid cell size in metres',
        ),
        DeclareLaunchArgument(
            'voxel_min_hits', default_value='1',
            description='Distinct cloud stamps needed per voxel',
        ),
        DeclareLaunchArgument(
            'voxel_window_s', default_value='5.0',
            description='Acquisition-time hit window for voxel filtering',
        ),
        DeclareLaunchArgument(
            'voxel_limit', default_value='400000',
            description='Maximum 8 cm voxels kept in the survey cloud',
        ),
        DeclareLaunchArgument(
            'slam', default_value='false',
            description='Also run SLAM Toolbox (requires ros-humble-slam-toolbox)',
        ),
        DeclareLaunchArgument(
            'slam_scan_topic', default_value='/raphael/scan_57',
            description='Single scan input for SLAM Toolbox',
        ),
        DeclareLaunchArgument(
            'use_sim_time', default_value='false',
            description='Use the /clock topic for node timestamps',
        ),
        DeclareLaunchArgument(
            'base_frame', default_value='base_link',
            description='Robot base frame',
        ),
        DeclareLaunchArgument(
            'odom_frame', default_value='odom',
            description='Odometry frame used for mapping',
        ),
        DeclareLaunchArgument(
            'fixed_frame', default_value='',
            description='Override the RViz fixed frame',
        ),
        DeclareLaunchArgument(
            'front_cloud_topic', default_value=FRONT_CLOUD,
            description='Front LiDAR point cloud topic',
        ),
        DeclareLaunchArgument(
            'rear_cloud_topic', default_value=REAR_CLOUD,
            description='Rear LiDAR point cloud topic',
        ),
        DeclareLaunchArgument(
            'extrinsics_file', default_value='',
            description='Calibration YAML; empty uses config/extrinsics.yaml',
        ),
        DeclareLaunchArgument(
            'convert_clouds', default_value='true',
            description='Start the 3D-to-2D scan converters',
        ),
        DeclareLaunchArgument(
            'mesh_xyz', default_value='0 0 0.18',
            description='CAD translation in the base frame',
        ),
        DeclareLaunchArgument(
            'mesh_rpy', default_value='1.57079633 0 1.57079633',
            description='CAD roll, pitch and yaw in radians',
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                str(share / 'launch' / 'raphael_rviz.launch.py')
            ),
            launch_arguments={
                'demo': 'true',
                'survey': 'true',
                'scene_mode': LaunchConfiguration('scene_mode'),
                'ros_domain_id': LaunchConfiguration('ros_domain_id'),
                'use_rviz': LaunchConfiguration('use_rviz'),
                'survey_output': LaunchConfiguration('survey_output'),
                'survey_extent': LaunchConfiguration('survey_extent'),
                'grid_resolution': LaunchConfiguration('grid_resolution'),
                'voxel_min_hits': LaunchConfiguration('voxel_min_hits'),
                'voxel_window_s': LaunchConfiguration('voxel_window_s'),
                'voxel_limit': LaunchConfiguration('voxel_limit'),
                'slam': LaunchConfiguration('slam'),
                'slam_scan_topic': LaunchConfiguration('slam_scan_topic'),
                'use_sim_time': LaunchConfiguration('use_sim_time'),
                'base_frame': LaunchConfiguration('base_frame'),
                'odom_frame': LaunchConfiguration('odom_frame'),
                'fixed_frame': LaunchConfiguration('fixed_frame'),
                'front_cloud_topic': LaunchConfiguration('front_cloud_topic'),
                'rear_cloud_topic': LaunchConfiguration('rear_cloud_topic'),
                'extrinsics_file': LaunchConfiguration('extrinsics_file'),
                'convert_clouds': LaunchConfiguration('convert_clouds'),
                'mesh_xyz': LaunchConfiguration('mesh_xyz'),
                'mesh_rpy': LaunchConfiguration('mesh_rpy'),
            }.items(),
        ),
    ])
    return LaunchDescription(actions)
