"""Compare saved findings with independent field measurements in the same map frame."""

import argparse
from collections import defaultdict
import csv
from dataclasses import dataclass
from math import isfinite, sqrt
from pathlib import Path
from statistics import mean, stdev
from tempfile import TemporaryDirectory

import numpy as np
from scipy.optimize import linear_sum_assignment

from .report_data import CATEGORY_MODULE, MODULES, number, read_findings


MANUAL_FIELDS = ('station_id', 'category', 'x', 'y', 'manual_value_mm_or_pct', 'notes')
STATION_FIELDS = ('station_id', 'module', 'category', 'x', 'y', 'unit', 'manual_value',
                  'finding_id', 'finding_x', 'finding_y', 'separation_m', 'automated_value',
                  'error', 'absolute_error', 'measurement_uncertainty', 'limit_operator',
                  'limit_value', 'limit_margin', 'threshold_flag', 'match_status', 'notes')
SUMMARY_FIELDS = ('module', 'unit', 'matched', 'unmatched', 'mean_signed_error', 'mae',
                  'rmse', 'sample_standard_deviation', 'worst_absolute_error',
                  'worst_station_id', 'threshold_status', 'flagged_stations')
PERCENT_CATEGORIES = set(MODULES['Slopes and ramps'])
MAGNITUDE_CATEGORIES = PERCENT_CATEGORIES | {'step_rise'}


@dataclass(frozen=True)
class Station:
    identifier: str
    category: str
    x: float
    y: float
    value: float
    notes: str


def read_stations(path):
    stations = []
    seen = set()
    with path.open(encoding='utf-8-sig', newline='') as stream:
        reader = csv.DictReader(stream)
        if not set(MANUAL_FIELDS).issubset(reader.fieldnames or ()):
            raise ValueError(f'{path}: expected columns {", ".join(MANUAL_FIELDS)}')
        for line, row in enumerate(reader, 2):
            identifier = (row['station_id'] or '').strip()
            category = (row['category'] or '').strip().lower()
            x, y, value = (number(row[key]) for key in ('x', 'y', 'manual_value_mm_or_pct'))
            if not identifier or category not in CATEGORY_MODULE or None in (x, y, value):
                raise ValueError(f'{path}:{line}: expected a station ID, supported metric, and finite numbers')
            if (identifier, category) in seen:
                raise ValueError(f'{path}:{line}: duplicate station ID and category')
            seen.add((identifier, category))
            stations.append(Station(identifier, category, x, y, value, row['notes'] or ''))
    if not stations:
        raise ValueError(f'{path}: no ground-truth stations')
    return stations


def unit_factor(category, unit):
    unit = str(unit).strip().lower()
    if category in PERCENT_CATEGORIES:
        return 1.0 if unit in ('%', 'pct', 'percent') else None
    return {'m': 1000.0, 'cm': 10.0, 'mm': 1.0}.get(unit)


def assign_neighbors(stations, candidates, radius):
    """Maximize one-to-one matches inside the radius, then minimize total distance."""
    if not candidates or not stations:
        return {}
    stations_xy = np.array([(station.x, station.y) for station in stations])
    finding_xy = np.array([(row[0]['x'], row[0]['y']) for row in candidates], dtype=float)
    delta = stations_xy[:, None, :] - finding_xy[None, :, :]
    distance = np.hypot(delta[:, :, 0], delta[:, :, 1])
    valid = distance <= radius
    # A dummy match must cost more than every possible change in valid distances.
    dummy = len(stations) + 1
    cost = np.full((len(stations), len(candidates) + len(stations)), float(dummy))
    cost[:, :len(candidates)] = np.where(valid, distance / radius, 2 * dummy)
    rows, cols = linear_sum_assignment(cost)
    return {i: (candidates[j], float(distance[i, j])) for i, j in zip(rows, cols)
            if j < len(candidates) and valid[i, j]}


def match_stations(findings, manual, radius):
    if not isfinite(radius) or radius <= 0:
        raise ValueError('Match radius must be positive')
    candidates = defaultdict(list)
    located = defaultdict(list)
    for row in findings:
        category = row['category']
        x, y = number(row.get('x')), number(row.get('y'))
        if category not in CATEGORY_MODULE or x is None or y is None:
            continue
        located[category].append((x, y))
        value = number(row.get('measured_value'))
        factor = unit_factor(category, row.get('unit'))
        if value is not None and factor is not None:
            candidates[category].append(({**row, 'x': x, 'y': y}, value, factor))

    by_category = defaultdict(list)
    for index, station in enumerate(manual):
        by_category[station.category].append((index, station))
    matches = {}
    for category, group in by_category.items():
        group.sort(key=lambda pair: pair[1].identifier)
        options = sorted(candidates[category], key=lambda option: option[0]['id'])
        assigned = assign_neighbors([station for _, station in group], options, radius)
        matches.update({group[i][0]: match for i, match in assigned.items()})

    rows = []
    for index, station in enumerate(manual):
        row = dict.fromkeys(STATION_FIELDS)
        row.update(station_id=station.identifier, module=CATEGORY_MODULE[station.category],
                   category=station.category, x=station.x, y=station.y,
                   unit='%' if station.category in PERCENT_CATEGORIES else 'mm',
                   manual_value=station.value, notes=station.notes)
        if index not in matches:
            neighbors = any(np.hypot(station.x - x, station.y - y) <= radius
                            for x, y in located[station.category])
            has_value = any(np.hypot(station.x - item['x'], station.y - item['y']) <= radius
                            for item, _, _ in candidates[station.category])
            row['match_status'] = ('candidate_used' if has_value else
                                   'no_usable_measurement' if neighbors else 'no_nearby_finding')
            rows.append(row)
            continue
        (finding, value, factor), separation = matches[index]
        automated = value * factor
        error = automated - station.value
        uncertainty = number(finding.get('uncertainty'))
        limit = finding.get('limit')
        row.update(finding_id=finding['id'], finding_x=finding['x'], finding_y=finding['y'],
                   separation_m=separation, automated_value=automated, error=error,
                   absolute_error=abs(error), match_status='matched',
                   measurement_uncertainty=uncertainty * factor
                   if uncertainty is not None and uncertainty >= 0 else None)
        if isinstance(limit, dict) and limit.get('operator') in ('<=', '>='):
            threshold = number(limit.get('value'))
            if threshold is not None:
                threshold *= factor
                uses_magnitude = limit.get('absolute', station.category in MAGNITUDE_CATEGORIES)
                reference = abs(station.value) if uses_magnitude else station.value
                row.update(limit_operator=limit['operator'], limit_value=threshold,
                           limit_margin=abs(reference - threshold))
        rows.append(row)
    return rows


def summarize(rows, threshold_fraction):
    if not isfinite(threshold_fraction) or not 0 < threshold_fraction <= 1:
        raise ValueError('Threshold fraction must be in (0, 1]')
    summaries = []
    for module, categories in MODULES.items():
        scoped = [row for row in rows if row['module'] == module]
        matched = [row for row in scoped if row['match_status'] == 'matched']
        summary = dict.fromkeys(SUMMARY_FIELDS)
        summary.update(module=module, unit='%' if categories[0] in PERCENT_CATEGORIES else 'mm',
                       matched=len(matched), unmatched=len(scoped) - len(matched),
                       threshold_status='no_matches', flagged_stations=0)
        if matched:
            errors = [row['error'] for row in matched]
            rmse = sqrt(mean(error**2 for error in errors))
            sigma = stdev(errors) if len(errors) > 1 else None
            worst = max(matched, key=lambda row: row['absolute_error'])
            summary.update(mean_signed_error=mean(errors), mae=mean(map(abs, errors)),
                           rmse=rmse, sample_standard_deviation=sigma,
                           worst_absolute_error=worst['absolute_error'], worst_station_id=worst['station_id'])
            has_limit = False
            for row in matched:
                if row['limit_value'] is None:
                    row['threshold_flag'] = 'no_limit'
                    continue
                has_limit = True
                envelope = max(rmse, 1.96 * (sigma or 0), row['absolute_error'],
                               row['measurement_uncertainty'] or 0)
                reasons = []
                if envelope > 0 and envelope >= row['limit_margin']:
                    reasons.append('reaches limit from manual value')
                if row['limit_value'] and envelope >= threshold_fraction * abs(row['limit_value']):
                    reasons.append('large relative to limit')
                row['threshold_flag'] = '; '.join(reasons) if reasons else 'clear'
                summary['flagged_stations'] += bool(reasons)
            summary['threshold_status'] = ('flagged' if summary['flagged_stations'] else
                                           'clear' if has_limit else 'no_limit')
        summaries.append(summary)
    return summaries


def md_cell(value):
    if value is None:
        return '—'
    if isinstance(value, float):
        return f'{value:.3f}'
    return str(value).replace('&', '&amp;').replace('<', '&lt;').replace('>', '&gt;').replace(
        '\\', '\\\\').replace('|', '\\|').replace('\r', ' ').replace('\n', ' ')


def md_table(headers, rows):
    def line(values):
        return '| ' + ' | '.join(map(md_cell, values)) + ' |'

    return '\n'.join([line(headers), line(['---'] * len(headers)), *(line(row) for row in rows)])


def write_validation(output, document, rows, summaries, radius, fraction):
    output.mkdir(parents=True, exist_ok=True)
    module_table = md_table(
        ('Module', 'Unit', 'Matched', 'Unmatched', 'MAE', 'RMSE', 'Sample SD', 'Worst absolute error',
         'Worst station', 'Threshold check'),
        ((row['module'], row['unit'], row['matched'], row['unmatched'], row['mae'], row['rmse'],
          row['sample_standard_deviation'], row['worst_absolute_error'], row['worst_station_id'],
          f"{row['threshold_status']} ({row['flagged_stations']})") for row in summaries))
    stations_table = md_table(
        ('Station', 'Metric', 'Unit', 'Manual', 'Automated', 'Error', 'Distance (m)', 'Finding',
         'Match', 'Threshold flag', 'Notes'),
        ((row['station_id'], row['category'], row['unit'], row['manual_value'], row['automated_value'],
          row['error'], row['separation_m'], row['finding_id'], row['match_status'],
          row['threshold_flag'], row['notes']) for row in rows))
    text = (
        '# Field validation\n\n'
        f"Profile **{md_cell(document.get('profile'))}** · frame **{md_cell(document.get('frame_id'))}**"
        f" · revision **{md_cell(document.get('map_revision'))}**\n\n"
        f'Matches use the same category, one finding per station, within {radius:g} m in the map XY plane. '
        'Errors are automated minus manual. Lengths are in mm and grades are in percentage points. '
        'Sample standard deviation requires at least two matched stations.\n\n'
        f'A threshold flag means the largest of module RMSE, 1.96 times sample SD, station absolute error '
        f'and reported uncertainty reaches the manual value’s distance to the configured limit, or '
        f'is at least {fraction:.0%} of that limit’s magnitude. Residuals include instrument, '
        'registration and manual reference error.\n\n'
        f'## Module summary\n\n{module_table}\n\n'
        f'## Station results\n\n{stations_table}\n'
    )
    with TemporaryDirectory(prefix='.validation-', dir=output) as temp:
        folder = Path(temp)
        for name, fields, records in (('validation_stations.csv', STATION_FIELDS, rows),
                                      ('validation_summary.csv', SUMMARY_FIELDS, summaries)):
            with (folder / name).open('w', encoding='utf-8', newline='') as stream:
                writer = csv.DictWriter(stream, fieldnames=fields)
                writer.writeheader()
                writer.writerows(records)
        (folder / 'validation_report.md').write_text(text, encoding='utf-8')
        for artifact in folder.iterdir():
            artifact.replace(output / artifact.name)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('findings', type=Path)
    parser.add_argument('ground_truth', type=Path)
    parser.add_argument('--radius', type=float, default=0.5, help='Maximum XY separation in metres')
    parser.add_argument('--threshold-fraction', type=float, default=0.25,
                        help='Flag error envelope at this fraction of the configured limit')
    parser.add_argument('--output', type=Path, default=Path('validation'))
    args = parser.parse_args(argv)
    try:
        document = read_findings(args.findings)
        stations = read_stations(args.ground_truth)
        rows = match_stations(document['findings'], stations, args.radius)
        summaries = summarize(rows, args.threshold_fraction)
        write_validation(args.output, document, rows, summaries, args.radius, args.threshold_fraction)
    except (OSError, ValueError) as error:
        parser.exit(1, f'Validation failed: {error}\n')
    matched = sum(row['matched'] for row in summaries)
    print(f'Matched {matched}/{len(stations)} stations. Saved validation reports to {args.output}')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
