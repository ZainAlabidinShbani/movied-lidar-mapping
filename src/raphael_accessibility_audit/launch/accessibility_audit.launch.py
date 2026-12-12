"""Start the measurement pipeline on the active survey ROS graph."""

from ament_index_python.packages import get_package_share_path
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    defaults = {
        'use_sim_time': ('false', bool),
        'standards_file': (str(get_package_share_path('raphael_accessibility_audit')
                               / 'config/standards_ada.yaml'), str),
        'output_dir': ('~/raphael_audit/live', str),
        'interval_m': ('0.5', float),
        'step_interval_m': ('0.10', float),
        'min_step_mm': ('5.0', float),
        'step_error_floor_mm': ('5.0', float),
        'base_height_m': ('0.0', float),
        'surface_kind': ('unknown', str),
        'update_period_s': ('2.0', float),
    }
    return LaunchDescription([
        *[DeclareLaunchArgument(name, default_value=value)
          for name, (value, _) in defaults.items()],
        Node(package='raphael_accessibility_audit', executable='accessibility_audit', output='screen',
             parameters=[{name: ParameterValue(LaunchConfiguration(name), value_type=kind)
                          for name, (_, kind) in defaults.items()}]),
    ])
