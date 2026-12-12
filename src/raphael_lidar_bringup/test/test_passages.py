import os

# Never join the robot's Zenoh graph from tests (see test_live_twin.py).
os.environ['RMW_IMPLEMENTATION'] = 'rmw_fastrtps_cpp'
os.environ['ROS_LOCALHOST_ONLY'] = '1'
os.environ['ROS_DOMAIN_ID'] = '175'
os.environ.pop('ZENOH_CONFIG_OVERRIDE', None)

from array import array  # noqa: E402

import numpy as np  # noqa: E402
import pytest  # noqa: E402
from nav_msgs.msg import OccupancyGrid  # noqa: E402

from raphael_lidar_bringup.passages import (  # noqa: E402
    FAIL_RGB, PassageParams, find_passages, grid_passages, load_map_yaml, main)


RES = 0.05
EXACT = PassageParams(width_correction=0.0)   # synthetic maps have exact walls


def _cells(metres):
    return int(round(metres / RES))


def _two_rooms(doors=((2.0, 0.80), (6.0, 1.20)), size=10.0):
    """Two rooms split by a wall at x = 5 m with doors (y_start, width)."""
    n = _cells(size)
    grid = np.zeros((n, n), dtype=np.int8)
    grid[:4, :] = grid[-4:, :] = grid[:, :4] = grid[:, -4:] = 100
    wall = slice(_cells(5.0) - 2, _cells(5.0) + 2)
    grid[:, wall] = 100
    for y, width in doors:
        grid[_cells(y):_cells(y) + _cells(width), wall] = 0
    return grid


def _at(passages, y):
    return min(passages, key=lambda p: abs(p.center[1] - y))


def test_narrow_door_is_red_and_wide_door_is_ok():
    passages = find_passages(_two_rooms(), RES, (0.0, 0.0), EXACT)
    assert len(passages) == 2
    narrow, wide = _at(passages, 2.4), _at(passages, 6.6)
    assert not narrow.ok and narrow.width == pytest.approx(0.80, abs=0.051)
    assert wide.ok and wide.width == pytest.approx(1.20, abs=0.051)
    assert narrow.center[0] == pytest.approx(5.0, abs=0.15)
    (x1, y1), (x2, y2) = narrow.ends                 # measured across the opening
    assert abs(x1 - x2) < 0.15 and abs(abs(y2 - y1) - 0.80) < 0.06
    assert passages[0] is narrow                     # narrowest first


def test_width_correction_is_added_and_can_turn_a_door_ok():
    params = PassageParams(width_correction=0.10)
    door = _at(find_passages(_two_rooms(doors=((2.0, 0.85),)), RES, (0.0, 0.0), params), 2.4)
    assert door.width == pytest.approx(0.95, abs=0.051) and door.ok


def test_narrow_hallway_is_red_along_its_whole_length():
    n = _cells(10.0)
    grid = np.zeros((n, n), dtype=np.int8)
    grid[:4, :] = grid[-4:, :] = grid[:, :4] = grid[:, -4:] = 100
    # A solid block from x = 3 to 7 m with a 0.70 m hallway through it at y = 5 m.
    grid[_cells(1.0):_cells(9.0), _cells(3.0):_cells(7.0)] = 100
    grid[_cells(5.0):_cells(5.7), _cells(3.0):_cells(7.0)] = 0
    passages = find_passages(grid, RES, (0.0, 0.0), EXACT)
    hallway = _at(passages, 5.35)
    assert not hallway.ok and hallway.width == pytest.approx(0.70, abs=0.051)
    assert hallway.narrow_length == pytest.approx(4.0, abs=0.3)
    assert np.all((hallway.narrow[:, 0] > 2.8) & (hallway.narrow[:, 0] < 7.2))


def test_corners_bollards_and_chair_legs_are_not_passages():
    n = _cells(8.0)
    grid = np.zeros((n, n), dtype=np.int8)
    grid[:4, :] = grid[-4:, :] = grid[:, :4] = grid[:, -4:] = 100
    # A 0.4 m column 0.6 m from the wall in an open room: people walk round it.
    grid[_cells(3.8):_cells(4.2), _cells(0.8):_cells(1.2)] = 100
    # Four chair legs (5 cm) 0.45 m apart: not walls.
    for x in (5.0, 5.5):
        for y in (5.0, 5.5):
            grid[_cells(y), _cells(x)] = 100
    assert find_passages(grid, RES, (0.0, 0.0), EXACT) == []


def test_unexplored_space_does_not_create_false_bottlenecks():
    grid = _two_rooms(doors=())
    n = grid.shape[0]
    grid[:, 4:_cells(5.0) - 2] = -1                    # west room not explored yet
    grid[_cells(4.8):_cells(5.2), _cells(5.5):_cells(5.9)] = 100   # crate 0.6 m off the wall
    assert find_passages(grid, RES, (0.0, 0.0), EXACT) == []
    assert n == grid.shape[0]


def test_grid_passages_reads_an_occupancy_grid_with_offset_origin():
    cells = _two_rooms()
    grid = OccupancyGrid()
    grid.info.resolution = RES
    grid.info.height, grid.info.width = cells.shape
    grid.info.origin.position.x, grid.info.origin.position.y = -3.0, 2.0
    grid.info.origin.orientation.w = 1.0
    grid.data = array('b', cells.tobytes())
    passages = grid_passages(grid, EXACT)
    narrow = min(passages, key=lambda p: p.width)
    assert narrow.center[0] == pytest.approx(2.0, abs=0.15)      # 5 m - 3 m
    assert narrow.center[1] == pytest.approx(4.4, abs=0.15)      # 2.4 m + 2 m


def test_command_line_checks_a_saved_map(tmp_path):
    from raphael_lidar_bringup.survey_report import write_grid
    cells = _two_rooms()
    grid = OccupancyGrid()
    grid.info.resolution = RES
    grid.info.height, grid.info.width = cells.shape
    grid.info.origin.orientation.w = 1.0
    grid.data = array('b', cells.tobytes())
    write_grid(tmp_path / 'map.pgm', grid)
    loaded, resolution, origin = load_map_yaml(tmp_path / 'map.yaml')
    assert np.array_equal(loaded, cells) and resolution == pytest.approx(RES)
    assert main([str(tmp_path / 'map.yaml'), '--correction', '0']) == 1   # one door fails
    rows = (tmp_path / 'map_passages.csv').read_text().splitlines()
    assert len(rows) == 3 and 'TOO NARROW' in rows[1] and ',ok,' in rows[2]
    from PIL import Image
    image = np.asarray(Image.open(tmp_path / 'map_passages.png').convert('RGB'))
    assert (np.abs(image.astype(int) - FAIL_RGB).sum(axis=2) < 30).any()   # red drawn


def test_passage_markers_are_red_for_narrow_and_blue_for_ok():
    from visualization_msgs.msg import Marker
    from raphael_lidar_bringup.twin_mapper import passage_markers
    passages = find_passages(_two_rooms(), RES, (0.0, 0.0), EXACT)
    markers = passage_markers(passages, 'raphael_twin_map', 0.90).markers
    assert markers[0].action == Marker.DELETEALL
    labels = [m for m in markers if m.ns == 'passage_label']
    assert sorted(m.text for m in labels) == ['0.80 m < 0.90', '1.20 m']
    red = [m for m in markers if m.color.r > 0.8 and m.color.g < 0.2]
    assert {m.ns for m in red} == {'passage_width', 'passage_too_narrow', 'passage_label'}
    assert all(len(m.points) == 2 for m in markers if m.ns == 'passage_width')
