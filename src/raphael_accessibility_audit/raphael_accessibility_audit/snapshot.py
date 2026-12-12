"""Read a mapper snapshot and write a unified findings report."""

import argparse
import csv
import json
from pathlib import Path
from tempfile import TemporaryDirectory

import numpy as np
import yaml

from .analysis import analyze
from .model import Grid, Scene, Settings, Standards


FIELDS = ('id', 'category', 'x', 'y', 'z', 'measured_value', 'unit', 'limit', 'pass_fail',
          'uncertainty', 'confidence', 'snapshot_path', 'reason', 'details')


def read_cloud(path):
    with path.open('rb') as stream:
        header = []
        for _ in range(64):
            line = stream.readline().decode('ascii').strip()
            if line == 'end_header':
                break
            header.append(line)
        else:
            raise ValueError(f'{path}: invalid PLY header')
        elements = [line for line in header if line.startswith('element ')]
        fields = [line for line in header if line.startswith('property ')]
        if (header[:2] != ['ply', 'format binary_little_endian 1.0']
                or len(elements) != 1 or not elements[0].startswith('element vertex ')
                or fields != ['property float x', 'property float y', 'property float z']):
            raise ValueError(f'{path}: expected the mapper’s binary XYZ PLY format')
        points = np.frombuffer(stream.read(), dtype='<f4')
    if points.size != 3 * int(elements[0].split()[-1]):
        raise ValueError(f'{path}: unexpected PLY point count')
    return points.reshape(-1, 3)


def read_grid(path):
    config = yaml.safe_load(path.read_text(encoding='utf-8'))
    with (path.parent / config['image']).open('rb') as stream:
        if stream.readline().strip() != b'P5':
            raise ValueError(f'{path}: expected a binary PGM map')
        dimensions = stream.readline()
        while dimensions.startswith(b'#'):
            dimensions = stream.readline()
        width, height = map(int, dimensions.split())
        if stream.readline().strip() != b'255':
            raise ValueError(f'{path}: expected 8-bit PGM samples')
        raw = np.frombuffer(stream.read(), dtype=np.uint8).reshape(height, width)[::-1]
    normalized = raw.astype(float) / 255.0
    occupied = normalized if config.get('negate', 0) else 1 - normalized
    cells = np.where(occupied > config.get('occupied_thresh', 0.65), 100,
                     np.where(occupied < config.get('free_thresh', 0.196), 0, -1))
    return Grid(cells, float(config['resolution']), tuple(config['origin']))


def read_route(path):
    with path.open(encoding='utf-8', newline='') as stream:
        reader = csv.DictReader(stream)
        if not {'x_m', 'y_m', 'z_m'}.issubset(reader.fieldnames or ()):
            raise ValueError(f'{path}: route CSV requires x_m, y_m and z_m')
        rows = list(reader)
    if not rows:
        raise ValueError(f'{path}: route is empty')
    frames = {row.get('frame') for row in rows if row.get('frame')}
    if len(frames) > 1:
        raise ValueError(f'{path}: route contains multiple frames')
    route = np.array([[float(row[key]) for key in ('x_m', 'y_m', 'z_m')] for row in rows])
    return route, next(iter(frames), None)


def read_observations(path):
    with np.load(path, allow_pickle=False) as store:
        stamps = store['stamp_ns']
        points = store['xyz']
    if stamps.shape != (len(points),) or stamps.dtype.kind not in 'iu' or points.shape[1:] != (3,):
        raise ValueError('Observation NPZ needs one integer stamp_ns per XYZ row')
    order = np.argsort(stamps, kind='stable')
    parts = np.split(order, np.flatnonzero(np.diff(stamps[order])) + 1)
    return tuple((int(stamps[part[0]]), points[part]) for part in parts if len(part))


def load_snapshot(path, *, route_path=None, fixture_route=False, observations=None):
    metadata_file = path / 'snapshot.json'
    metadata = json.loads(metadata_file.read_text()) if metadata_file.is_file() else {}
    if fixture_route:
        route, route_frame = np.array([[-3.9, 0, 0], [3.9, 0, 0]]), 'odom'
    else:
        route_path = route_path or path / 'trajectory.csv'
        if not route_path.is_file():
            raise ValueError('Provide --route for a legacy snapshot, or --fixture-route for the corridor demo')
        route, route_frame = read_route(route_path)
    frame = metadata.get('frame_id', route_frame or 'odom')
    if route_frame and frame != route_frame:
        raise ValueError('The route and snapshot frames differ')
    return Scene(read_cloud(path / 'cloud.ply'), route, read_grid(path / 'occupancy.yaml'),
                 frame, metadata.get('map_revision', 0), metadata.get('stamp_ns', 0),
                 str(path.resolve()), read_observations(observations) if observations else ())


def write_findings(output, result):
    output.mkdir(parents=True, exist_ok=True)
    with TemporaryDirectory(prefix='.findings-', dir=output) as temp:
        folder = Path(temp)
        (folder / 'findings.json').write_text(
            json.dumps(result, indent=2, allow_nan=False) + '\n', encoding='utf-8')
        with (folder / 'findings.csv').open('w', encoding='utf-8', newline='') as stream:
            writer = csv.DictWriter(stream, fieldnames=FIELDS)
            writer.writeheader()
            for record in result['findings']:
                row = dict(record)
                for key in ('limit', 'details'):
                    if row[key] is not None:
                        row[key] = json.dumps(row[key], allow_nan=False, separators=(',', ':'))
                writer.writerow(row)
        for filename in ('findings.csv', 'findings.json'):
            (folder / filename).replace(output / filename)


def main(argv=None):
    from ament_index_python.packages import get_package_share_path

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('snapshot', type=Path)
    parser.add_argument('--output', type=Path, help='Defaults to the selected snapshot directory')
    parser.add_argument('--standards', type=Path, default=get_package_share_path(
        'raphael_accessibility_audit') / 'config/standards_ada.yaml')
    route = parser.add_mutually_exclusive_group()
    route.add_argument('--route', type=Path, help='CSV in the same frame as the snapshot')
    route.add_argument('--fixture-route', action='store_true', help='Use the bundled demo centerline')
    parser.add_argument('--observations', type=Path, help='NPZ with registered xyz and stamp_ns arrays')
    parser.add_argument('--interval', type=float, default=0.5)
    parser.add_argument('--step-interval', type=float, default=0.10)
    parser.add_argument('--min-step-mm', type=float, default=5.0)
    parser.add_argument('--step-error-floor-mm', type=float, default=5.0)
    parser.add_argument('--base-height-m', type=float, default=0.0)
    parser.add_argument('--surface-kind', choices=('unknown', 'walking', 'ramp'), default='unknown')
    args = parser.parse_args(argv)
    try:
        scene = load_snapshot(args.snapshot, route_path=args.route, fixture_route=args.fixture_route,
                              observations=args.observations)
        settings = Settings(args.interval, args.step_interval, args.min_step_mm, args.step_error_floor_mm,
                            args.base_height_m, args.surface_kind)
        result = analyze(scene, Standards(args.standards), settings)
        output = args.output or args.snapshot
        write_findings(output, result)
    except (OSError, KeyError, ValueError, yaml.YAMLError) as exc:
        parser.exit(1, f'Audit failed: {exc}\n')
    print(f'Saved {len(result["findings"])} findings to {output}')
    return 0
