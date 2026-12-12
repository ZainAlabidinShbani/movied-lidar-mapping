import numpy as np

from raphael_autonomy.coverage import choose_target


def test_reachable_viewpoint_faces_gap_without_entering_it():
    traversable = np.array([[1, 1, 0, 1]], dtype=bool)
    surveyed = [[1, 1, 0, 0]]
    target = choose_target(traversable, surveyed, [[1, 1, 1, 1]], (0, 0))
    assert (target.row, target.column, target.heading, target.path_cells) == (0, 1, 0, 1)


def test_target_excluded_or_gap_outside_scope():
    assert choose_target([[1, 0]], [[1, 0]], [[1, 1]], (0, 0), {(0, 0)}) is None
    assert choose_target([[1, 0]], [[1, 0]], [[1, 0]], (0, 0)) is None
