from setuptools import setup


name = 'raphael_perception_3d'

setup(
    name=name,
    version='0.1.0',
    packages=[name],
    description='Persistent geometry observation primitives for MoviEd',
    maintainer='ZainAlabidinShbani',
    maintainer_email='ZainAlabidinShbani@users.noreply.github.com',
    license='Apache-2.0',
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + name]),
        ('share/' + name, ['package.xml']),
    ],
    tests_require=['pytest'],
)
