from glob import glob

from setuptools import setup


package_name = 'raphael_lidar_bringup'

setup(
    name=package_name,
    version='0.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', [f'resource/{package_name}']),
        (f'share/{package_name}', ['package.xml']),
        (f'share/{package_name}/launch', glob('launch/*.launch.py')),
        (f'share/{package_name}/config', glob('config/*.rviz') + glob('config/*.yaml')),
        (f'share/{package_name}/meshes', ['meshes/movied.stl']),
        (f'share/{package_name}/urdf', glob('urdf/*.urdf*')),
        (f'share/{package_name}/rviz', glob('rviz/*.rviz')),
    ],
    scripts=['scripts/record_field_bag.sh', 'scripts/estimate_lidar_mount.py'],
    install_requires=['setuptools'],
    maintainer='ZainAlabidinShbani',
    maintainer_email='ZainAlabidinShbani@users.noreply.github.com',
    description="Launch files for Raphael's Livox LiDARs.",
    license='Apache-2.0',
    entry_points={'console_scripts': [
        'raphael_scan_demo = raphael_lidar_bringup.scan_demo:main',
        'raphael_lidar_fusion = raphael_lidar_bringup.lidar_fusion:main',
        'raphael_survey_mapper = raphael_lidar_bringup.survey_mapper:main',
        'raphael_survey_report = raphael_lidar_bringup.survey_report:main',
        'raphael_twin_overlay = raphael_lidar_bringup.twin_overlay:main',
        'raphael_object_detector = raphael_lidar_bringup.object_detector:main',
        'raphael_twin_mapper = raphael_lidar_bringup.twin_mapper:main',
        'raphael_check_passages = raphael_lidar_bringup.passages:main',
        'raphael_heading_check = raphael_lidar_bringup.heading_check:main',
    ]},
)
