import numpy as np

from raphael_autonomy.grid_alignment import align


def test_cropped_survey_tiles_preserve_unknown_space():
    source = np.array([[0, 100]])
    assert align(source, (1, 0, 0, 1), (1, 4), (0, 0, 0, 1)).tolist() == [[-1, 0, 100, -1]]


def test_map_yaw_is_respected():
    source = np.array([[0, 100]])
    result = align(source, (1, 0, np.pi / 2, 1), (2, 1), (0, 0, 0, 1))
    assert result.tolist() == [[0], [100]]
