"""Run the read-only watchdog with explicit clock and activation modes."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import LifecycleNode


CLOCK_MODES = {'hardware': False, 'simulation': True, 'replay': True}


def watchdog(context):
    mode = LaunchConfiguration('mode').perform(context)
    if mode not in CLOCK_MODES:
        raise ValueError('Specify mode:=hardware, simulation, or replay')
    autostart = LaunchConfiguration('autostart').perform(context)
    if autostart not in ('true', 'false'):
        raise ValueError('Specify autostart:=true or false')
    config = LaunchConfiguration('params_file').perform(context)
    parameters = [config] if config else []
    parameters.append({'use_sim_time': CLOCK_MODES[mode], 'start_active': autostart == 'true'})
    return [LifecycleNode(
        package='raphael_fleet_supervisor', executable='fleet_watchdog',
        name='fleet_watchdog', namespace='', parameters=parameters, output='screen',
    )]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('mode'),
        DeclareLaunchArgument('params_file', default_value=''),
        DeclareLaunchArgument('autostart', default_value='false'),
        OpaqueFunction(function=watchdog),
    ])
