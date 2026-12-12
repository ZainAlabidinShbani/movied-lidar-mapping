import json
import os
from pathlib import Path

# Never join the robot's Zenoh graph from tests (see test_live_twin.py).
os.environ['RMW_IMPLEMENTATION'] = 'rmw_fastrtps_cpp'
os.environ['ROS_LOCALHOST_ONLY'] = '1'
os.environ['ROS_DOMAIN_ID'] = '174'
os.environ.pop('ZENOH_CONFIG_OVERRIDE', None)

from array import array  # noqa: E402

import numpy as np  # noqa: E402
import pytest  # noqa: E402
import yaml  # noqa: E402
from nav_msgs.msg import OccupancyGrid  # noqa: E402

from raphael_lidar_bringup.live_map import (  # noqa: E402
    VoxelMap, map_colours, new_session_dir, save_map)
from raphael_lidar_bringup.safety import FORBIDDEN_TOPICS  # noqa: E402


PACKAGE = Path(__file__).resolve().parents[1]


def test_voxel_map_merges_repeats_and_exports_only_confirmed_voxels():
    voxels = VoxelMap(size=0.1, min_hits=2)
    wall = np.column_stack([np.zeros(50), np.linspace(0.05, 4.95, 50), np.full(50, 0.55)])
    assert voxels.add(wall) == 50
    assert len(voxels.cloud()) == 0                 # seen once: not exported yet
    assert voxels.add(wall + [0.01, 0.01, 0.0]) == 0   # same voxels, no growth
    assert len(voxels) == 50 and len(voxels.cloud()) == 50
    voxels.add([[3.0, 3.0, 1.0]])                   # one-off noise point
    assert len(voxels) == 51 and len(voxels.cloud()) == 50
    assert np.all(np.diff(voxels.keys) > 0)         # stays sorted
    assert voxels.add(np.empty((0, 3))) == 0
    assert voxels.add([[np.nan, 0.0, 0.0]]) == 0


def test_voxel_map_handles_negative_coordinates_and_its_limit():
    voxels = VoxelMap(size=0.05, limit=10, min_hits=1)
    points = np.column_stack([np.arange(-20, 0) * 0.05, np.full(20, -3.0), np.full(20, -0.1)])
    assert voxels.add(points) == 10
    assert voxels.full and len(voxels.cloud()) == 10


def _grid():
    grid = OccupancyGrid()
    grid.header.frame_id = 'raphael_twin_map'
    grid.info.resolution = 0.05
    grid.info.width, grid.info.height = 40, 20
    grid.info.origin.position.x, grid.info.origin.position.y = -1.0, -0.5
    grid.info.origin.orientation.w = 1.0
    cells = np.full((20, 40), -1, dtype=np.int8)
    cells[5:15, 5:35] = 0
    cells[5, 5:35] = 100
    grid.data = array('b', cells.tobytes())
    return grid


def test_save_map_writes_a_loadable_map_and_overwrites_cleanly(tmp_path):
    session = new_session_dir(tmp_path / 'maps')
    assert session.name.startswith('map_')
    trajectory = [(1, 0.0, 0.0, 0.0, 0, 0, 0, 1), (2, 3.0, 4.0, 0.0, 0, 0, 0, 1)]
    cloud = np.random.default_rng(1).random((100, 3)).astype(np.float32)
    info = save_map(session, 'raphael_twin_map', 'raphael_base_link', _grid(), cloud, trajectory)
    assert info['distance_driven_m'] == pytest.approx(5.0)
    assert info["free_area_m2"] == pytest.approx(9 * 30 * 0.0025, abs=0.05)
    meta = yaml.safe_load((session / 'map.yaml').read_text())
    assert meta['image'] == 'map.pgm' and meta['resolution'] == pytest.approx(0.05)
    assert meta['origin'][:2] == pytest.approx([-1.0, -0.5])
    assert (session / 'map.pgm').read_bytes().startswith(b'P5\n40 20\n255\n')
    ply = (session / 'cloud.ply').read_bytes()
    assert b'element vertex 100' in ply and b'property uchar green' in ply
    body = np.frombuffer(ply[ply.index(b'end_header\n') + 11:],
                         dtype=[('xyz', '<f4', 3), ('rgb', 'u1', 3)])
    assert len(body) == 100 and np.allclose(body['xyz'], cloud)
    r, g, b = body['rgb'].T.astype(int)
    assert np.all(g > r) and np.all(g > b)   # green
    lines = (session / 'trajectory.csv').read_text().splitlines()
    assert len(lines) == 3 and lines[2].startswith('2,raphael_twin_map,raphael_base_link,3.0000')
    # An autosave overwrites the same files and leaves no staging files behind.
    save_map(session, 'raphael_twin_map', 'raphael_base_link', _grid(), cloud[:10], trajectory)
    assert b'element vertex 10' in (session / 'cloud.ply').read_bytes()
    assert sorted(p.name for p in session.iterdir()) == [
        'cloud.ply', 'map.pgm', 'map.yaml', 'map_info.json', 'trajectory.csv']
    assert json.loads((session / 'map_info.json').read_text())['cloud_points'] == 10
    assert all(p.stat().st_mode & 0o044 == 0o044 for p in session.iterdir())  # shareable


def test_save_map_without_a_2d_map_still_saves_the_3d_map(tmp_path):
    info = save_map(tmp_path, 'm', 'b', None, np.zeros((3, 3)), [])
    assert info['cloud_points'] == 3 and not (tmp_path / 'map.pgm').exists()


def test_twin_mapper_node_publishes_only_map_topics():
    import rclpy
    from raphael_lidar_bringup.twin_mapper import (
        MAP_CLOUD_TOPIC, MAP_PATH_TOPIC, SAVE_SERVICE, TwinMapper)
    context = rclpy.Context()
    rclpy.init(context=context)
    try:
        node = TwinMapper(node_name='twin_mapper_probe', context=context,
                          parameter_overrides=[])
        topics = {pub.topic_name for pub in node.publishers}
        assert {MAP_CLOUD_TOPIC, MAP_PATH_TOPIC} <= topics
        assert not topics & FORBIDDEN_TOPICS
        assert SAVE_SERVICE in {srv.srv_name for srv in node.services}
        assert node.save() == (False, 'Nothing to save yet: no map from slam_toolbox '
                                      'and no 3D points')
        node.destroy_node()
    finally:
        rclpy.shutdown(context=context)


def _launch_actions(**overrides):
    from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
    try:
        share = Path(get_package_share_directory('raphael_lidar_bringup'))
    except PackageNotFoundError:
        pytest.skip('raphael_lidar_bringup is not installed in this environment')
    import importlib.util
    from launch import LaunchContext
    from launch.actions import DeclareLaunchArgument
    spec = importlib.util.spec_from_file_location(
        'live_twin_launch', share / 'launch' / 'raphael_live_twin.launch.py')
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    context = LaunchContext()
    for entity in module.generate_launch_description().entities:
        if isinstance(entity, DeclareLaunchArgument):
            context.launch_configurations[entity.name] = ''.join(
                part.perform(context) for part in entity.default_value)
    context.launch_configurations.update({'use_rviz': 'false', **overrides})
    return module.launch_nodes(context)


def test_live_launch_mapping_adds_namespaced_slam_and_the_map_saver():
    from launch_ros.actions import Node
    plain = [a for a in _launch_actions() if isinstance(a, Node)]
    assert not any(n.node_package == 'slam_toolbox' for n in plain)
    nodes = [a for a in _launch_actions(mapping='true') if isinstance(a, Node)]
    slam = [n for n in nodes if n.node_package == 'slam_toolbox']
    assert len(slam) == 1
    assert slam[0].expanded_node_namespace == '/raphael/twin' or \
        slam[0]._Node__node_namespace == '/raphael/twin'
    assert any(n.node_executable == 'raphael_twin_mapper' for n in nodes)
    with pytest.raises(ValueError, match='mapping'):
        _launch_actions(mapping='true', fusion='false', detect='false')


def test_slam_config_never_uses_the_robot_frames_or_map_saver():
    config = yaml.safe_load((PACKAGE / 'config/live_mapping.yaml').read_text())
    params = config['/**']['ros__parameters']
    assert params['mode'] == 'mapping' and params['use_map_saver'] is False
    assert not {'map_frame', 'odom_frame', 'base_frame', 'scan_topic', 'map_name'} & set(params)


def test_map_colours_are_green_and_lighter_higher_up():
    rgb = map_colours([[0, 0, -0.1], [0, 0, 1.0], [0, 0, 9.0]]).astype(int)
    assert np.all(rgb[:, 1] > rgb[:, 0]) and np.all(rgb[:, 1] > rgb[:, 2])
    assert rgb[0].sum() < rgb[1].sum() < rgb[2].sum()
