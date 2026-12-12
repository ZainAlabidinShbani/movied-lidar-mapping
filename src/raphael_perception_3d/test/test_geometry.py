import numpy as np
import pytest

from raphael_perception_3d.geometry import (
    corridor_section, door_clearance, fit_plane, protrusion_extent, ramp_grades,
    step_rise,
)


def ground(offset=0.0, xgrade=0.0, ygrade=0.0):
    return fit_plane(
        [(x, y, offset + xgrade * x + ygrade * y) for x in range(3) for y in range(3)],
        0.001,
    )


def wall(y):
    return fit_plane([(x, y, z) for x in range(3) for z in range(3)], 0.001)


def test_corridor_and_door_are_measured_at_a_bracketed_section():
    left, right = wall(1.2), wall(-1.2)
    assert corridor_section(left, right, [1, 0, 0.6], [0, 1])[0] == pytest.approx(2.4)
    assert corridor_section(left, right, [1, 2, 0.6], [0, 1]) is None
    leaf, stop = wall(0.45), wall(-0.45)
    assert door_clearance(leaf, stop, [1, 0, 0.6], [0, 1], verified_door_state=False) is None
    result = door_clearance(leaf, stop, [1, 0, 0.6], [0, 1], verified_door_state=True)
    assert result[0] == pytest.approx(0.9)


def test_protrusion_ramp_and_step_outputs_in_metric_units():
    extent = protrusion_extent([(0, 0.9, 0.8), (1, 0.9, 1.2), (2, 1, 1)],
                               wall(1.2), ground(), [0, -1])
    assert extent == pytest.approx((0.3, 0.8, 1.2))
    ramp = ground(0, 0.075, -0.02)
    assert ramp_grades(ramp, [1, 0]) == pytest.approx((7.5, -2))
    assert step_rise(ramp, ground(0.015, 0.075, -0.02), [1, 0]) == pytest.approx(0.015)


def test_seeded_ransac_excludes_outlier_and_rejects_collinear_data():
    points = [(x, y, 0) for x in range(3) for y in range(3)] + [(1, 1, 2)]
    fit = fit_plane(points, 0.001)
    assert fit.support == 9
    assert fit.normal == pytest.approx([0, 0, 1])
    assert fit_plane([(x, 0, 0) for x in range(9)], 0.001) is None
