from glob import glob

from setuptools import setup


name = 'raphael_fleet_supervisor'

setup(
    name=name,
    version='0.1.0',
    packages=[name],
    description='Read-only lifecycle health and charging supervision for MoviEd',
    maintainer='ZainAlabidinShbani',
    maintainer_email='ZainAlabidinShbani@users.noreply.github.com',
    license='Apache-2.0',
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + name]),
        ('share/' + name, ['package.xml']),
        ('share/' + name + '/launch', glob('launch/*.launch.py')),
        ('share/' + name + '/deploy', glob('deploy/*.service')),
    ],
    tests_require=['pytest'],
    entry_points={'console_scripts': [
        'fleet_watchdog = raphael_fleet_supervisor.watchdog:main',
    ]},
)
