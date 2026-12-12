import csv
import json
from math import pi, sqrt

import numpy as np
from PIL import Image
import pytest

from raphael_accessibility_audit.generate_audit_report import generate
from raphael_accessibility_audit.report_floor_plan import map_xy, place_labels
from raphael_accessibility_audit.validate_ground_truth import (
    MANUAL_FIELDS, match_stations, read_stations, summarize, write_validation,
)


def measurement(identifier, category='corridor_width', x=9.0, y=21.5, value=1.005, unit='m',
                limit=0.915, operator='>='):
    return {
        'id': identifier, 'category': category, 'x': x, 'y': y, 'z': 0.1,
        'measured_value': value, 'unit': unit, 'limit': {'operator': operator, 'value': limit},
        'pass_fail': 'pass', 'uncertainty': 0.025 if unit == 'm' else 0.05,
        'confidence': None, 'snapshot_path': None,
    }


def write_csv(path, fields, records):
    with path.open('w', newline='') as stream:
        writer = csv.writer(stream)
        writer.writerow(fields)
        writer.writerows(records)


def test_floor_plan_transform_and_coincident_pins():
    points = map_xy([[10, 20], [10, 22], [8, 20]], (10, 20, pi / 2))
    assert points == pytest.approx(np.array([[0, 0], [2, 0], [0, 2]]))
    labels = np.array(place_labels([[30, 50]] * 9, ((0, 0), (150, 150)), 20))
    distances = np.linalg.norm(labels[:, None] - labels[None, :], axis=2)
    assert np.min(distances[np.triu_indices(9, 1)]) >= 19.9


def test_self_contained_report_renders_pdf_and_links_evidence(tmp_path):
    survey, output = tmp_path / 'survey', tmp_path / 'report'
    survey.mkdir()
    (survey / 'occupancy.pgm').write_bytes(b'P5\n4 3\n255\n' + bytes([0, 254, 254, 0] * 3))
    (survey / 'occupancy.yaml').write_text(
        'image: occupancy.pgm\nresolution: 1.0\norigin: [10, 20, 1.57079632679]\n')
    write_csv(survey / 'trajectory.csv', ('frame', 'x_m', 'y_m', 'z_m'),
              [('odom', 9, 20.25, 0), ('odom', 9, 23.75, 0)])
    (survey / 'cloud.ply').write_text('ply evidence from survey')
    (survey / 'camera').mkdir()
    Image.new('RGB', (60, 40), 'orange').save(survey / 'camera' / 'corridor-1.jpg')
    outside = tmp_path / 'private.png'
    Image.new('RGB', (60, 40), 'black').save(outside)
    findings = [measurement('corridor-1'), measurement('issue-2', 'door_width', value=0.8)]
    findings[1].update(pass_fail='fail', reason='Recorded <script>alert("x")</script>',
                       photo_path=str(outside))
    document = {'frame_id': 'odom', 'map_revision': 4, 'profile': 'test_profile', 'findings': findings}
    (survey / 'findings.json').write_text(json.dumps(document))
    generate(survey, output, robot_id='MoviEd 9', survey_date='2026-12-09', dpi=150)
    html = (output / 'audit_report.html').read_text()
    assert 'MoviEd 9' in html and '2026-12-09' in html
    assert '@media print' in html and 'window.print()' in html
    assert 'data:image/png;base64,' in html and 'data:image/jpeg;base64,' in html
    assert 'data:application/octet-stream;base64,' in html and 'href="#evidence-' in html
    assert 'id="finding-1"' in html and 'id="finding-2"' in html
    assert '&lt;script&gt;' in html and 'private.png' not in html
    assert html.count('Download 3D snapshot') == 1
    assert (output / 'audit_report.pdf').read_bytes().startswith(b'%PDF')
    with Image.open(output / 'floor_plan.png') as plan:
        assert plan.width >= 1900 and plan.height >= 1150

    (survey / 'snapshot.json').write_text(json.dumps({'map_revision': 5, 'frame_id': 'odom'}))
    with pytest.raises(ValueError, match='different map_revision'):
        generate(survey, output)


def test_validation_converts_units_and_reports_all_modules(tmp_path):
    truth = tmp_path / 'manual.csv'
    write_csv(truth, MANUAL_FIELDS, [
        ('W1', 'corridor_width', 0, 0, 1000, 'wall | tape'),
        ('W2', 'corridor_width', 2, 0, 1100, ''),
        ('D1', 'door_width', 3, 0, 822, ''),
        ('P1', 'protrusion_depth', 4, 0, 95, ''),
        ('R1', 'running_slope', 5, 0, -4.8, ''),
        ('T1', 'step_rise', 6, 0, 9.0, ''),
        ('T2', 'step_rise', 20, 0, 7.0, ''),
    ])
    findings = [
        measurement('width-one', x=0.2, y=0, value=1.020),
        measurement('width-two', x=2, y=0, value=1.070),
        measurement('door-one', 'door_width', 3, 0, 0.802, limit=0.815),
        measurement('intrusion', 'protrusion_depth', 4, 0, 10.1, 'cm', 10, '<='),
        measurement('grade', 'running_slope', 5, 0, -5.2, '%', 5.0, '<='),
        measurement('step', 'step_rise', 6, 0, 8.7, 'mm', 6.4, '<='),
    ]
    rows = match_stations(findings, read_stations(truth), 0.4)
    results = summarize(rows, 0.25)
    assert [row['error'] for row in rows[:6]] == pytest.approx([20, -30, -20, 6, -0.4, -0.3])
    assert rows[-1]['match_status'] == 'no_nearby_finding'
    assert len(results) == 5
    width = results[0]
    assert width['mae'] == pytest.approx(25)
    assert width['rmse'] == pytest.approx(sqrt(650))
    assert width['sample_standard_deviation'] == pytest.approx(sqrt(1250))
    assert width['worst_absolute_error'] == pytest.approx(30)
    assert results[1]['threshold_status'] == 'flagged'
    assert results[1]['sample_standard_deviation'] is None
    assert results[3]['threshold_status'] == 'flagged'
    write_validation(tmp_path, {'profile': 'ADA screening', 'frame_id': 'odom'}, rows, results, 0.4, 0.25)
    markdown = (tmp_path / 'validation_report.md').read_text()
    assert 'wall \\| tape' in markdown and 'Worst absolute error' in markdown
    with (tmp_path / 'validation_stations.csv').open() as stream:
        assert len(list(csv.DictReader(stream))) == len(rows)
    with (tmp_path / 'validation_summary.csv').open() as stream:
        assert len(list(csv.DictReader(stream))) == 5


def test_matching_is_category_aware_and_does_not_reuse_findings(tmp_path):
    truth = tmp_path / 'manual.csv'
    write_csv(truth, MANUAL_FIELDS, [
        ('A', 'door_width', 0.05, 0, 900, ''),
        ('B', 'door_width', -0.15, 0, 900, ''),
        ('C', 'corridor_width', 0, 0, 900, ''),
    ])
    findings = [
        measurement('nearest-to-both', 'door_width', 0, 0),
        measurement('reachable-only-by-a', 'door_width', 0.20, 0),
        measurement('no-width-value', 'corridor_width', 0, 0, None),
    ]
    rows = match_stations(findings, read_stations(truth), 0.2)
    assert [row['finding_id'] for row in rows] == ['reachable-only-by-a', 'nearest-to-both', None]
    assert rows[-1]['match_status'] == 'no_usable_measurement'
