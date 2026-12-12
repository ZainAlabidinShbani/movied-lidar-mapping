from glob import glob

from setuptools import setup


name = 'raphael_autonomy'

setup(
    name=name,
    version='0.1.0',
    packages=[name],
    description='Coverage goal selection and Nav2 integration configuration for MoviEd',
    maintainer='ZainAlabidinShbani',
    maintainer_email='ZainAlabidinShbani@users.noreply.github.com',
    license='Apache-2.0',
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + name]),
        ('share/' + name, ['package.xml']),
        ('share/' + name + '/config', glob('config/*.yaml')),
    ],
    tests_require=['pytest'],
    entry_points={'console_scripts': [
        'coverage_advisor = raphael_autonomy.coverage_node:main',
    ]},
)
