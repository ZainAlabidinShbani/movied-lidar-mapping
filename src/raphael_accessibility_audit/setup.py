from glob import glob

from setuptools import setup


NAME = 'raphael_accessibility_audit'

setup(
    name=NAME,
    version='0.1.0',
    packages=[NAME],
    data_files=[
        ('share/ament_index/resource_index/packages', [f'resource/{NAME}']),
        (f'share/{NAME}', ['package.xml']),
        (f'share/{NAME}/config', glob('config/*.yaml')),
        (f'share/{NAME}/launch', glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    maintainer='ZainAlabidinShbani',
    maintainer_email='ZainAlabidinShbani@users.noreply.github.com',
    description='Trajectory-based accessibility measurements from Raphael surveys',
    license='Apache-2.0',
    entry_points={'console_scripts': [
        'audit_snapshot = raphael_accessibility_audit.snapshot:main',
        'accessibility_audit = raphael_accessibility_audit.node:main',
        'generate_audit_report = raphael_accessibility_audit.generate_audit_report:main',
        'validate_ground_truth = raphael_accessibility_audit.validate_ground_truth:main',
    ]},
)
