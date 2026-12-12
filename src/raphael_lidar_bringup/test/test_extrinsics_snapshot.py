from math import cos, sin
from pathlib import Path
from xml.etree import ElementTree

from nav_msgs.msg import OccupancyGrid
import numpy as np
import pytest
import xacro
import yaml

from raphael_lidar_bringup.extrinsics import validate_extrinsics
from raphael_lidar_bringup.survey_report import write_grid
from raphael_lidar_bringup.voxel_cloud import VoxelCloud


PACKAGE = Path(__file__).resolve().parents[1]


def test_hardware_mounts_use_all_six_coordinates_and_optional_frames(tmp_path):
    profile = yaml.safe_load((PACKAGE / 'config/extrinsics.yaml').read_text())
    with pytest.raises(ValueError, match=r'hardware.front.frame'):
        validate_extrinsics(PACKAGE / 'config/extrinsics.yaml', 'hardware', 'chassis')
    profile['hardware'] = {
        'front': {'frame': 'front_measured', 'xyz': [0.31, 0.04, 0.35], 'rpy': [0.1, -0.3, 0.07]},
        'rear': {'frame': 'rear_measured', 'xyz': [-0.32, 0.01, 0.33], 'rpy': [0, 0.2, 3.14]},
        'camera': {'frame': 'camera_optical', 'xyz': [0.1, 0, 0.4], 'rpy': [-1.57, 0, -1.57]},
    }
    config = tmp_path / 'measured.yaml'
    config.write_text(yaml.safe_dump(profile))
    validate_extrinsics(config, 'hardware', 'chassis')
    robot = ElementTree.fromstring(xacro.process_file(
        str(PACKAGE / 'urdf/movied.urdf.xacro'),
        mappings={'hardware_mounts': 'true', 'extrinsics_file': str(config),
                  'base_frame': 'chassis'}).toxml())
    front = robot.find("joint[@name='front_lidar_mount']")
    assert front.find('parent').get('link') == 'chassis'
    assert front.find('child').get('link') == 'front_measured'
    assert front.find('origin').attrib == {'xyz': '0.31 0.04 0.35', 'rpy': '0.1 -0.3 0.07'}
    assert {joint.get('name') for joint in robot.findall('joint')} == {
        'front_lidar_mount', 'rear_lidar_mount', 'camera_mount'}


def test_grid_yaml_preserves_origin_yaw(tmp_path):
    grid = OccupancyGrid(data=[-1])
    grid.info.width = grid.info.height = 1
    grid.info.resolution = 0.1
    grid.info.origin.position.x = 2.5
    grid.info.origin.position.y = -1.2
    grid.info.origin.orientation.z = sin(-0.3 / 2)
    grid.info.origin.orientation.w = cos(-0.3 / 2)
    write_grid(tmp_path / 'occupancy.pgm', grid)
    meta = yaml.safe_load((tmp_path / 'occupancy.yaml').read_text())
    assert meta['origin'] == pytest.approx([2.5, -1.2, -0.3])


def test_voxel_filter_needs_distinct_stamps_and_expires_old_hits():
    cloud = VoxelCloud(size=0.08, limit=10, min_hits=2, window_s=2.0)
    xyz = np.array([[0.01, 0.0, 0.0], [0.02, 0.0, 0.0], [0.15, 0.0, 0.0]])
    cloud.observe(xyz, 1_000_000_000, 57, 1_000_000_000)
    cloud.observe(xyz, 1_000_000_000, 58, 1_000_000_000)
    assert len(cloud.points(1_000_000_000)) == 0
    cloud.observe(xyz[:1], 2_000_000_000, 57, 2_000_000_000)
    assert cloud.points(2_000_000_000) == pytest.approx(xyz[:1])
    assert len(cloud.points(3_100_000_000)) == 0


def test_default_voxel_samples_pick_earliest_observation_in_stable_order():
    cloud = VoxelCloud(size=0.08, limit=10, min_hits=1, window_s=2.0)
    late = np.array([[0.04, 0.0, 0.0], [0.2, 0.0, 0.0]])
    early = np.array([[0.01, 0.0, 0.0], [-0.2, 0.0, 0.0]])
    cloud.observe(late, 2, 58, 2)
    cloud.observe(early, 1, 57, 2)
    assert cloud.points(10**12) == pytest.approx(np.array([early[1], early[0], late[1]]))
