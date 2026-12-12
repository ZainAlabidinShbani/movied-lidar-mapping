import csv
import json
from pathlib import Path

import numpy as np
import pytest

from raphael_accessibility_audit.analysis import analyze
from raphael_accessibility_audit.model import Grid, Measurement, Scene, Settings, Standards
from raphael_accessibility_audit.snapshot import FIELDS, load_snapshot, write_findings


PACKAGE = Path(__file__).resolve().parents[1]
WORKSPACE = PACKAGE.parents[1]
ADA = Standards(PACKAGE / 'config/standards_ada.yaml')


def mesh(x, y, z):
    a, b = np.meshgrid(x, y, indexing='ij')
    return np.column_stack((a.ravel(), b.ravel(), np.broadcast_to(z(a, b), a.shape).ravel()))


def ground(fn):
    return mesh(np.linspace(-2.2, 2.2, 111), np.linspace(-1.1, 1.1, 48), fn)


def wall(x, y):
    points = mesh(x, np.linspace(0.08, 2.05, 29), lambda a, b: y)
    return points[:, (0, 2, 1)]


def synthetic(cloud, observations=()):
    return Scene(cloud, np.array([[-1.85, 0, 0], [1.85, 0, 0]]),
                 Grid(np.zeros((100, 100), dtype=np.int16), 0.1, (-5, -5, 0)),
                 'odom', 12, 3_000_000_000, '/synthetic/snapshot', observations)


def category(result, key):
    return [record for record in result['findings'] if record['category'] == key]


# Only the checked-in fixture: survey_runs/ holds whatever runs the user made,
# including facility-scene runs that older builds labelled corridor_width.csv.
@pytest.mark.parametrize('path', [WORKSPACE / 'src/raphael_corridor_example'])
def test_saved_corridor_fixture(path, tmp_path):
    scene = load_snapshot(path, fixture_route=True)
    result = analyze(scene, ADA, Settings(surface_kind='walking'))
    with (path / 'corridor_width.csv').open() as stream:
        fixture = {row['station']: row for row in csv.DictReader(stream)}
    if fixture['protrusion']['status'] == 'measured':
        assert result['minimum_corridor_width_m'] == pytest.approx(2.1, abs=0.03)
        assert any(row['measured_value'] == pytest.approx(0.30, abs=0.035)
                   for row in category(result, 'protrusion_depth'))
    else:
        assert any(row['pass_fail'] == 'unknown' and row['x'] > 1.5
                   for row in category(result, 'corridor_width'))
    assert any(observation['measured_value'] == pytest.approx(2.4, abs=0.03)
               for observation in category(result, 'corridor_width'))
    assert not category(result, 'door_width')  # The fixture has a side recess.
    write_findings(tmp_path, result)
    exported = json.loads((tmp_path / 'findings.json').read_text())
    with (tmp_path / 'findings.csv').open() as stream:
        reader = csv.DictReader(stream)
        assert tuple(reader.fieldnames) == FIELDS
        assert [row['id'] for row in reader] == [row['id'] for row in exported['findings']]
    assert exported['snapshot_path'] == str(path.resolve())


def test_ramp_and_protrusion():
    floor = ground(lambda x, y: 0.08 * x + 0.025 * y)
    wall_x = np.linspace(-2.2, 2.2, 111)
    front_face = wall(np.linspace(-0.3, 0.3, 21), 0.90)
    front_face = front_face[(front_face[:, 2] >= 0.85) & (front_face[:, 2] <= 1.34)]
    top = mesh(np.linspace(-0.3, 0.3, 21), np.linspace(0.9, 1.19, 16), lambda x, y: 1.34)
    cloud = np.vstack((floor, wall(wall_x, -1.2), wall(wall_x, 1.2), front_face, top))
    result = analyze(synthetic(cloud), ADA, Settings(surface_kind='ramp'))
    assert all(row['measured_value'] == pytest.approx(8.0, abs=0.1)
               for row in category(result, 'running_slope')[1:-1])
    assert all(row['measured_value'] == pytest.approx(2.5, abs=0.1)
               for row in category(result, 'cross_slope')[1:-1])
    target, = category(result, 'protrusion_depth')
    assert target['measured_value'] == pytest.approx(0.30, abs=0.025)
    assert 0.76 < target['details']['floor_clearance_m'] < 0.91
    assert target['pass_fail'] == 'fail'
    assert not category(result, 'step_rise')


def test_step_uses_independent_observations_and_reports_an_interval():
    floor = ground(lambda x, y: np.where(x < 0, 0.0, 0.024) + 0.007 * y)
    rng = np.random.default_rng(42)
    frames = []
    for i in range(5):
        points = floor.copy()
        points[:, 2] += rng.normal(0, 0.0008, len(points))
        frames.append((1_000_000_000 + i * 120_000_000, points))
    results = analyze(synthetic(floor, tuple(frames)), ADA, Settings())
    step, = category(results, 'step_rise')
    assert step['measured_value'] == pytest.approx(24, abs=1)
    assert step['confidence'] == 0.95
    lo, hi = step['details']['interval_mm']
    assert lo < 24 < hi
    assert step['pass_fail'] == 'fail'
    repeated = [(1_000_000_000, frame) for _, frame in frames]
    coarse, = category(analyze(synthetic(floor, repeated), ADA, Settings()), 'step_rise')
    assert coarse['pass_fail'] == 'review'
    assert coarse['measured_value'] is None


def test_standards_check_uncertainty_and_review_unmeasured_bevels():
    origin = np.zeros(3)
    step = Measurement('step_rise', origin, 10.0, 'mm', 1.0, 0.95)
    _, verdict, reason = ADA.evaluate(step, 'walking')
    assert verdict == 'review' and 'bevel' in reason
    corridor = Measurement('corridor_width', origin, 0.92, 'm', 0.025)
    assert ADA.evaluate(corridor, 'walking')[1] == 'review'
    iso = Standards(PACKAGE / 'config/standards_iso21542.yaml')
    assert iso.evaluate(corridor, 'walking')[:2] == (None, 'review')


@pytest.mark.parametrize(('angle_deg', 'expected'), [(90, 'open'), (45, 'ajar'), (0, 'closed')])
def test_door_jamb_leaf_segmentation(angle_deg, expected):
    # Frame at x=0 with a 1.0 m opening in a wider corridor on both sides.
    wide_x = np.r_[np.linspace(-2.2, -0.16, 50), np.linspace(0.16, 2.2, 50)]
    throat_x = np.linspace(-0.14, 0.14, 16)
    shoulders = [mesh(offsets, np.linspace(0.2, 1.9, 27), lambda y, z: 0.0)[:, (2, 0, 1)]
                 for offsets in (np.linspace(-1.2, -0.50, 20), np.linspace(0.50, 1.2, 20))]
    hinge_angle = np.deg2rad(angle_deg)
    leaf = mesh(np.linspace(0.0, 0.93, 30), np.linspace(0.1, 1.95, 29), lambda t, z: 0.0)
    panel = np.column_stack((np.sin(hinge_angle) * leaf[:, 0],
                             -0.47 + np.cos(hinge_angle) * leaf[:, 0], leaf[:, 1]))
    cloud = np.vstack((ground(lambda x, y: 0.0), wall(wide_x, -1.2), wall(wide_x, 1.2),
                       wall(throat_x, -0.5), wall(throat_x, 0.5), panel, *shoulders))
    result = analyze(synthetic(cloud), ADA, Settings())
    door, = category(result, 'door_width')
    assert door['details']['door_state'] == expected
    if expected == 'open':
        assert door['measured_value'] == pytest.approx(0.97, abs=0.05)
    else:
        assert door['measured_value'] is None
        assert door['pass_fail'] == 'review'
