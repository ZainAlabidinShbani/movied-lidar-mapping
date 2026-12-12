"""Generate a printable, self-contained accessibility audit from one saved survey."""

import argparse
from base64 import b64encode
from collections import Counter, defaultdict
from dataclasses import dataclass
from datetime import datetime, timezone
from html import escape
from io import BytesIO
import json
from pathlib import Path
from tempfile import TemporaryDirectory

import numpy as np
from PIL import Image, ImageOps
import yaml

from .report_data import MODULES, STATUSES, STATUS_LABEL, number, pretty_category, read_findings
from .report_floor_plan import COLORS, draw_floor_plan
from .snapshot import read_grid, read_route


CSS = """
:root { color-scheme: light; --ink: #17283b; --muted: #4a5d71; --line: #cbd6e1; --paper: #fff; }
* { box-sizing: border-box; }
body { margin: 0; color: var(--ink); background: #eaf0f6; font: 16px/1.5 system-ui, sans-serif; }
main { max-width: 1050px; margin: 2rem auto; padding: 2.5rem; border: 1px solid var(--line); background: var(--paper); }
header { border-top: 6px solid #1464a0; border-bottom: 1px solid var(--line); padding: 1.3rem 0 1rem; }
h1 { margin: 0; font-size: clamp(2rem, 5vw, 3rem); line-height: 1.12; }
h2 { font-size: 1.42rem; margin: 2rem 0 .65rem; }
h3, p { margin: .25rem 0 .5rem; }
button { font: inherit; margin-top: .8rem; padding: .45rem .8rem; color: white; background: #164a71; border: 0; border-radius: .25rem; cursor: pointer; }
.meta, .metrics { display: grid; grid-template-columns: repeat(auto-fit, minmax(155px, 1fr)); gap: .55rem 1rem; }
dl { margin: .6rem 0; }
dt { color: var(--muted); font-size: .82rem; }
dd { margin: 0; font-weight: 600; overflow-wrap: anywhere; }
table { width: 100%; border-collapse: collapse; table-layout: auto; font-size: .91rem; }
th, td { padding: .4rem .5rem; border-bottom: 1px solid var(--line); text-align: left; }
thead th { background: #eaf1f8; }
caption { text-align: left; margin-bottom: .35rem; color: var(--muted); }
figure { margin: 0; }
.plan { width: 100%; height: auto; border: 1px solid var(--line); }
.caption, figcaption { color: var(--muted); font-size: .88rem; }
.issue { border: 1px solid var(--line); border-left: 4px solid var(--status); padding: .8rem 1rem; margin: .75rem 0; break-inside: avoid; }
.issue h3 { display: flex; align-items: baseline; justify-content: space-between; gap: .5rem; }
.status { color: var(--status); font-size: .9rem; font-weight: 750; white-space: nowrap; }
.pin { background: var(--status); color: #fff; border-radius: 999px; padding: .15rem .45rem; font-size: .85rem; }
.photo { display: block; max-width: min(100%, 560px); max-height: 420px; object-fit: contain; margin-top: .45rem; }
a { color: #115688; text-underline-offset: .15em; }
@media (max-width: 700px) {
  main { padding: 1rem; margin: 0; }
  th, td { padding: .3rem .2rem; }
  .table { overflow-x: auto; }
}
@page { size: A4; margin: 15mm; }
@media print {
  body { background: white; font-size: 10pt; -webkit-print-color-adjust: exact; print-color-adjust: exact; }
  main { max-width: none; padding: 0; margin: 0; border: 0; }
  .print { display: none; }
  .plan { max-height: 155mm; object-fit: contain; }
  thead { display: table-header-group; }
  tr, .issue, figure { break-inside: avoid; }
  h2, h3 { break-after: avoid; }
}
"""


@dataclass(frozen=True)
class Evidence:
    path: Path
    content: bytes | None
    key: str


def display_number(value, unit=''):
    value = number(value)
    if value is None:
        return 'Unrecorded'
    return f'{value:.4g} {unit}'.strip()


def display_limit(limit, unit):
    if not isinstance(limit, dict) or number(limit.get('value')) is None:
        return 'No configured limit'
    operator = {'>=': '≥', '<=': '≤'}.get(limit.get('operator'), '')
    reference = limit.get('reference')
    return (f"{operator} {display_number(limit['value'], unit)}".strip()
            + (f' ({reference})' if reference else ''))


def date_text(snapshot, document, survey, explicit):
    if explicit:
        return explicit
    for metadata in (snapshot, document):
        for key in ('survey_date', 'captured_at', 'date'):
            if metadata.get(key):
                return str(metadata[key])
    stamp = number(snapshot.get('stamp_ns') or document.get('stamp_ns'))
    if stamp and 946684800e9 <= stamp < 4102444800e9:
        return datetime.fromtimestamp(stamp / 1e9, timezone.utc).strftime('%Y-%m-%d %H:%M:%S UTC')
    try:
        return datetime.strptime(survey.name.split('-')[0], '%Y%m%dT%H%M%SZ').strftime(
            '%Y-%m-%d %H:%M:%S UTC (snapshot date)')
    except ValueError:
        return 'Unrecorded'


def relative_evidence(survey, name):
    if not isinstance(name, str) or not name:
        return None
    path = (survey / name).resolve()
    if path.is_relative_to(survey) and path.exists():
        return path
    return None


def photo_bytes(path):
    with Image.open(path) as source:
        image = ImageOps.exif_transpose(source)
        image.thumbnail((1400, 1000), getattr(Image, "Resampling", Image).LANCZOS)
        if image.mode in ('RGBA', 'LA') or 'transparency' in image.info:
            alpha = image.convert('RGBA')
            background = Image.new('RGB', alpha.size, 'white')
            background.paste(alpha, mask=alpha.getchannel('A'))
            image = background
        else:
            image = image.convert('RGB')
        result = BytesIO()
        image.save(result, format='JPEG', quality=89, optimize=True)
        return result.getvalue()


def resolve_evidence(survey, findings):
    images = {'.png', '.jpg', '.jpeg', '.webp'}
    identifiers = {row['id'] for row in findings}
    photos = {}
    for directory in (survey, survey / 'camera', survey / 'camera_snapshots', survey / 'evidence'):
        if directory.is_dir():
            for path in sorted(directory.iterdir()):
                path = path.resolve()
                if (path.is_relative_to(survey) and path.is_file() and path.suffix.lower() in images
                        and (directory != survey or path.stem in identifiers)):
                    photos.setdefault(path.stem, path)
    evidence = {}

    def register(path, is_photo):
        if path not in evidence:
            evidence[path] = Evidence(path, photo_bytes(path) if is_photo else None,
                                      f'evidence-{len(evidence) + 1}')
        return evidence[path]

    common_cloud = relative_evidence(survey, 'cloud.ply')
    for row in findings:
        details = row.get('details')
        if not isinstance(details, dict):
            details = {}
        photo = relative_evidence(survey, row.get('photo_path') or details.get('photo_path'))
        if photo is None and isinstance(row.get('photo_url'), str) and row['photo_url'].startswith('/evidence/'):
            photo = relative_evidence(survey, row['photo_url'].lstrip('/'))
        photo = photo or photos.get(row['id'])
        cloud = relative_evidence(survey, row.get('cloud_path') or details.get('cloud_path'))
        if cloud is None:
            location = relative_evidence(survey, row.get('snapshot_path'))
            if location is not None and location.is_dir():
                cloud = relative_evidence(survey, str(location / 'cloud.ply'))
            elif location is not None and location.suffix.lower() == '.ply':
                cloud = location
        cloud = cloud or common_cloud
        row['evidence'] = []
        if photo is not None and photo.is_file() and photo.suffix.lower() in images:
            row['evidence'].append(register(photo, True))
        if cloud is not None and cloud.is_file() and cloud.suffix.lower() == '.ply':
            row['evidence'].append(register(cloud, False))
    for path in sorted(set(photos.values())):
        register(path, True)
    return list(evidence.values())


def prepare_findings(document):
    findings = []
    for index, source in enumerate(document['findings'], 1):
        row = dict(source)
        coordinates = {axis: number(row.get(axis)) for axis in ('x', 'y', 'z')}
        if coordinates['x'] is None or coordinates['y'] is None:
            raise ValueError(f"{row['id']}: a floor plan pin requires finite XY coordinates")
        status = row.get('pass_fail')
        row.update(coordinates, pin=index, pass_fail=status if status in STATUSES else 'unknown')
        unit = str(row.get('unit') or '')
        uncertainty, confidence = number(row.get('uncertainty')), number(row.get('confidence'))
        row['measured_text'] = display_number(row.get('measured_value'), unit)
        row['limit_text'] = display_limit(row.get('limit'), unit)
        row['uncertainty_text'] = 'Unrecorded'
        if uncertainty is not None and uncertainty >= 0:
            row['uncertainty_text'] = '±' + display_number(uncertainty, unit)
            if confidence is not None and 0 < confidence <= 1:
                row['uncertainty_text'] += f' ({confidence:.0%} nominal)'
        row['coordinates_text'] = ', '.join(
            f'{axis.upper()} {value:.3f} m' if value is not None else f'{axis.upper()} Unrecorded'
            for axis, value in coordinates.items())
        findings.append(row)
    return findings


def summaries(findings):
    statuses = defaultdict(Counter)
    for row in findings:
        statuses[row['category']][row['pass_fail']] += 1
    categories = [(pretty_category(category), *(counts[status] for status in STATUSES))
                  for category, counts in sorted(statuses.items())]
    totals = [sum(counts[status] for counts in statuses.values()) for status in STATUSES]
    categories.append(('Total', *totals))
    uncertainty = []
    for module, types in MODULES.items():
        scoped = [row for row in findings if row['category'] in types]
        units = defaultdict(list)
        for row in scoped:
            value = number(row.get('uncertainty'))
            if value is not None and value >= 0:
                units[str(row.get('unit') or '')].append(value)
        bounds = '; '.join('±' + display_number(max(values), unit) for unit, values in sorted(units.items()))
        stated = sum(map(len, units.values()))
        uncertainty.append((module, bounds or 'Unrecorded', f'{stated}/{len(scoped)}'))
    return categories, uncertainty


def html_table(headers, rows, caption=None):
    head = ''.join(f'<th scope="col">{escape(str(value))}</th>' for value in headers)
    body = ''.join('<tr><th scope="row">' + escape(str(row[0])) + '</th>'
                   + ''.join(f'<td>{escape(str(value))}</td>' for value in row[1:]) + '</tr>' for row in rows)
    label = f'<caption>{escape(caption)}</caption>' if caption else ''
    return f'<div class="table"><table>{label}<thead><tr>{head}</tr></thead><tbody>{body}</tbody></table></div>'


def html_dl(values, css):
    items = ''.join(f'<div><dt>{escape(label)}</dt><dd>{escape(str(value))}</dd></div>'
                    for label, value in values)
    return f'<dl class="{css}">{items}</dl>'


def html_report(path, data, floor_plan):
    sections = [
        '<!doctype html><html lang="en"><head><meta charset="utf-8">',
        '<meta name="viewport" content="width=device-width, initial-scale=1">',
        '<title>Accessibility audit</title>', f'<style>{CSS}</style></head><body><main>',
        '<header><h1>Accessibility audit</h1>',
        '<button class="print" type="button" onclick="window.print()">Print / save PDF</button></header>',
        html_dl(data['metadata'], 'meta'),
        '<section><h2>Executive summary</h2>',
        html_table(['Category', *STATUS_LABEL.values()], data['summary']),
        '<h3>Stated measurement uncertainty</h3>',
        html_table(('Module', 'Largest stated margin by unit', 'Findings with a margin'),
                   data['uncertainty'], 'Individual margins and confidence are shown on finding cards.'),
        '</section><section><h2>Annotated floor plan</h2><figure>',
        '<img class="plan" alt="Occupancy map with robot trajectory and numbered findings" src="data:image/png;base64,',
        b64encode(floor_plan.read_bytes()).decode('ascii'), '">',
        '<figcaption>Pin numbers match the findings below. Leader lines mark the measured locations.</figcaption>',
        '</figure></section><section><h2>Findings</h2>',
    ]
    for row in data['findings']:
        status, pin = row['pass_fail'], row['pin']
        links = ' · '.join(f'<a href="#{asset.key}">{escape("Camera image" if asset.content else "3D snapshot")}</a>'
                           for asset in row['evidence'])
        sections.extend([
            f'<article class="issue" id="finding-{pin}" style="--status:{COLORS[status]}">',
            f'<h3><span><span class="pin">{pin}</span> {escape(pretty_category(row["category"]))}</span>'
            f'<span class="status">{STATUS_LABEL[status]}</span></h3>',
            html_dl((('Finding ID', row['id']), ('Location', row['coordinates_text']),
                     ('Measured', row['measured_text']), ('Limit', row['limit_text']),
                     ('Uncertainty margin', row['uncertainty_text'])), 'metrics'),
            f'<p>{escape(str(row["reason"]))}</p>' if row.get('reason') else '',
            f'<p>{links}</p>' if links else '', '</article>',
        ])
    if not data['findings']:
        sections.append('<p>No findings were recorded for this survey.</p>')
    sections.append('</section>')
    if data['evidence']:
        sections.append('<section><h2>Evidence</h2>')
        for asset in data['evidence']:
            filename = escape(asset.path.name)
            if asset.content:
                encoded = b64encode(asset.content).decode('ascii')
                sections.append(f'<figure id="{asset.key}"><figcaption>{filename}</figcaption>'
                                f'<img class="photo" alt="Camera evidence {filename}" '
                                f'src="data:image/jpeg;base64,{encoded}"></figure>')
            else:
                encoded = b64encode(asset.path.read_bytes()).decode('ascii')
                sections.append(f'<p id="{asset.key}"><a download="{filename}" '
                                f'href="data:application/octet-stream;base64,{encoded}">'
                                f'Download 3D snapshot · {filename}</a></p>')
        sections.append('</section>')
    sections.append('</main></body></html>\n')
    path.write_text(''.join(sections), encoding='utf-8')


def generate(survey, output, *, findings_file=None, trajectory_file=None,
             robot_id=None, survey_date=None, dpi=250, pdf=True):
    survey, output = survey.resolve(), output.resolve()
    document = read_findings(findings_file or survey / 'findings.json')
    snapshot_file = survey / 'snapshot.json'
    snapshot = json.loads(snapshot_file.read_text(encoding='utf-8')) if snapshot_file.is_file() else {}
    if not isinstance(snapshot, dict):
        raise ValueError('snapshot.json must contain one survey metadata object')
    route, route_frame = read_route(trajectory_file or survey / 'trajectory.csv')
    frames = {frame for frame in (route_frame, document.get('frame_id'), snapshot.get('frame_id')) if frame}
    if len(frames) > 1:
        raise ValueError('The trajectory, findings and snapshot frames differ')
    for field in ('map_revision', 'stamp_ns'):
        if snapshot.get(field) and document.get(field) and snapshot[field] != document[field]:
            raise ValueError(f'Findings and snapshot have different {field} values')
    grid = read_grid(survey / 'occupancy.yaml')
    if (not np.isfinite(route).all() or grid.resolution <= 0 or len(grid.origin) != 3
            or not np.isfinite([grid.resolution, *grid.origin]).all()
            or not grid.cells.size or not 150 <= dpi <= 400):
        raise ValueError('Expected finite map and route geometry and image resolution of 150–400 dpi')
    findings = prepare_findings(document)
    summary, uncertainty = summaries(findings)
    data = {
        'metadata': [
            ('Survey date', date_text(snapshot, document, survey, survey_date)),
            ('Robot ID', robot_id or snapshot.get('robot_id') or document.get('robot_id') or 'Unrecorded'),
            ('Standard profile', document.get('profile') or 'Unrecorded'),
            ('Map frame', next(iter(frames), 'Unrecorded')),
            ('Map revision', document.get('map_revision') or snapshot.get('map_revision') or 'Unrecorded'),
        ],
        'summary': summary,
        'uncertainty': uncertainty,
        'findings': findings,
        'evidence': resolve_evidence(survey, findings),
    }
    output.mkdir(parents=True, exist_ok=True)
    with TemporaryDirectory(prefix='.audit-report-', dir=output) as temp:
        folder = Path(temp)
        floor_plan = folder / 'floor_plan.png'
        draw_floor_plan(floor_plan, grid, route, findings, dpi)
        html_report(folder / 'audit_report.html', data, floor_plan)
        if pdf:
            from .report_pdf import pdf_report

            pdf_report(folder / 'audit_report.pdf', output, data, floor_plan)
        for name in ('floor_plan.png', 'audit_report.pdf', 'audit_report.html'):
            if (folder / name).is_file():
                (folder / name).replace(output / name)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('survey', type=Path)
    parser.add_argument('--findings', type=Path, help='Use findings from another output directory')
    parser.add_argument('--trajectory', type=Path, help='Override the saved trajectory CSV')
    parser.add_argument('--output', type=Path, help='Defaults to the selected survey directory')
    parser.add_argument('--robot-id')
    parser.add_argument('--survey-date', help='Recorded survey date or timestamp for the report')
    parser.add_argument('--dpi', type=int, default=250, help='Floor-plan image resolution (150–400)')
    parser.add_argument('--html-only', action='store_true', help='Skip rendering a separate PDF')
    args = parser.parse_args(argv)
    output = args.output or args.survey
    try:
        generate(args.survey, output, findings_file=args.findings, trajectory_file=args.trajectory,
                 robot_id=args.robot_id, survey_date=args.survey_date, dpi=args.dpi,
                 pdf=not args.html_only)
    except (OSError, KeyError, ValueError, yaml.YAMLError) as error:
        parser.exit(1, f'Report generation failed: {error}\n')
    print(f'Saved audit report and floor plan to {output}')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
