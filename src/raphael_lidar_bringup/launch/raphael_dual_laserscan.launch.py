"""Convert the two Raphael Livox point clouds into separate 2D scans."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

from raphael_lidar_bringup.topics import FRONT_CLOUD, REAR_CLOUD


def generate_launch_description():
    parameters = {
        'target_frame': '',
        'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool),
        'transform_tolerance': 0.1,
        'min_height': 0.10,
        'max_height': 1.50,
        'range_min': 0.35,
        'range_max': 40.0,
        'angle_min': -3.14159,
        'angle_max': 3.14159,
        'angle_increment': 0.0174,
        'scan_time': 0.1,
        'use_inf': True,
    }

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('front_cloud_topic', default_value=FRONT_CLOUD),
        DeclareLaunchArgument('rear_cloud_topic', default_value=REAR_CLOUD),
        *[
            Node(
                package='pointcloud_to_laserscan',
                executable='pointcloud_to_laserscan_node',
                name=f'livox_{sensor}_to_scan',
                remappings=[
                    ('cloud_in', LaunchConfiguration(f'{position}_cloud_topic')),
                    ('scan', f'/raphael/scan_{sensor}'),
                ],
                parameters=[parameters],
                output='screen',
            )
            for position, sensor in (('front', 57), ('rear', 58))
        ],
    ])
