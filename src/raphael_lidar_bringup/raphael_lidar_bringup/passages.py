"""Clear width of passages, hallways and doorways in a 2D occupancy map.

A passage is a neck in the free space: a free cell with walls on two
opposite sides. For every free cell the distance transform gives its nearest
wall cell. Where two neighbouring free cells have their nearest walls in
opposite directions, the cells sit on the centre line between two facing
walls, and the clear width there is the face-to-face distance between those
two walls. This rejects room corners (the two walls are perpendicular, not
opposite) by construction.

Filters, so that only places a person or wheelchair would pass are reported:
  - walls: occupied components smaller than min_obstacle_extent (chair and
    table legs, specks of noise) are not walls; a gap between them is no
    passage
  - widths below min_gap (0.40 m) are a gap behind furniture or a SLAM leak
    through a wall junction; nobody walks through those
  - free space must continue `approach` metres on both ends of the neck
    (rejects dead-end niches)
  - bottlenecks only: if both ends of the neck are joined nearby (within
    `detour` metres) by space wider than the neck, people simply go around:
    a gap between a bollard and a wall is not a passage. A narrow door
    between two rooms has no such nearby way round, so it is always checked.
    Unexplored cells count as possible way round, so a half-built map does
    not raise false alarms; the width itself is only ever measured between
    walls that were seen
  - unknown cells are neither walls nor free: unexplored edges are never
    measured

Each connected stretch of neck cells narrower than check_max is one passage,
reported at its narrowest point. ok = width >= required_width (0.90 m by
default, the usual minimum clear width for an accessible route). Widths are
face to face on the grid, so they are accurate to about one cell (5 cm),
plus width_correction: a SLAM map draws walls about half a cell thicker on
each side than they are. On the simulated facility, slam_toolbox maps read
0.10 m narrow (mean over 9 doorways, spread 0.07-0.14 m), so maps from SLAM
use width_correction = 0.10; exact maps use 0.
"""

from dataclasses import dataclass, field
import math

import csv

import numpy as np
from scipy import ndimage


@dataclass
class PassageParams:
    required_width: float = 0.90       # m; narrower passages fail (red)
    check_max: float = 1.60            # m; wider necks are not reported at all
    min_gap: float = 0.40              # m; narrower gaps are not passages (or map leaks)
    min_obstacle_extent: float = 0.30  # m; smaller occupied blobs are not walls
    approach: float = 0.50             # m of free space needed on both ends
    opposite_cos: float = -0.70        # walls this opposite (>= ~135 deg apart)
    detour: float = 2.5                # m; a way round within this makes it no bottleneck
    width_correction: float = 0.0      # m added to every width (0.10 for SLAM maps)
    occupied_threshold: int = 65       # OccupancyGrid value counted as occupied
    free_threshold: int = 25           # values 0 .. this are free


@dataclass
class Passage:
    width: float                       # m, face to face at the narrowest point
    center: tuple                      # (x, y) of the narrowest point
    ends: tuple                        # ((x, y), (x, y)) wall faces across it
    ok: bool
    narrow: np.ndarray = field(repr=False, default=None)  # (M, 2) xy narrower than required
    narrow_length: float = 0.0         # m of passage narrower than required


# Neighbour offsets (row, col): right, up, and both diagonals.
_OFFSETS = ((0, 1), (1, 0), (1, 1), (1, -1))


def _walls(cells, params, resolution):
    occupied = cells >= params.occupied_threshold
    labels, count = ndimage.label(occupied, structure=np.ones((3, 3), dtype=bool))
    if not count:
        return occupied
    keep = np.zeros(count + 1, dtype=bool)
    for index, region in enumerate(ndimage.find_objects(labels), start=1):
        extent = max(region[0].stop - region[0].start, region[1].stop - region[1].start)
        keep[index] = extent * resolution >= params.min_obstacle_extent
    return keep[labels]


def _shift(array, dr, dc):
    """View of array[r + dr, c + dc] aligned with array[r, c] (inner region)."""
    rows, cols = array.shape[-2:]
    r0, r1 = max(0, -dr), rows - max(0, dr)
    c0, c1 = max(0, -dc), cols - max(0, dc)
    return (np.s_[..., r0:r1, c0:c1], np.s_[..., r0 + dr:r1 + dr, c0 + dc:c1 + dc])


def neck_widths(cells, resolution, params=None):
    """Per cell: clear width (m) where the cell is on a neck, else inf; plus wall ends."""
    params = params or PassageParams()
    cells = np.asarray(cells)
    free = (cells >= 0) & (cells <= params.free_threshold)
    walls = _walls(cells, params, resolution)
    width = np.full(cells.shape, np.inf)
    ends = np.zeros((4,) + cells.shape, dtype=np.int32)       # r1, c1, r2, c2
    if not walls.any() or not free.any():
        return width, ends, free
    _, nearest = ndimage.distance_transform_edt(~walls, return_indices=True)
    grid = np.indices(cells.shape)
    vector = nearest - grid                                     # to the nearest wall cell
    for dr, dc in _OFFSETS:
        here, there = _shift(cells, dr, dc)
        v1, v2 = vector[here].astype(float), vector[there].astype(float)
        v2 = v2 + np.array([dr, dc])[:, None, None]             # as seen from `here`
        n1, n2 = np.hypot(*v1), np.hypot(*v2)
        with np.errstate(invalid='ignore', divide='ignore'):
            cos = (v1 * v2).sum(axis=0) / (n1 * n2)
        q1, q2 = nearest[here], nearest[there]
        across = np.hypot(*(q1 - q2).astype(float))
        # Wall cell centres are one cell further apart than the wall faces.
        w = (across - 1.0) * resolution + params.width_correction
        ok = (free[here] & free[there] & (cos <= params.opposite_cos)
              & (w >= params.min_gap) & (w < params.check_max))
        better = ok & (w < width[here])
        target = width[here]
        target[better] = w[better]
        width[here] = target
        for k, value in enumerate((q1[0], q1[1], q2[0], q2[1])):
            slot = ends[k][here]
            slot[better] = value[better]
            ends[k][here] = slot
    return width, ends, free


def find_passages(cells, resolution, origin_xy, params=None):
    """Passages narrower than check_max in an occupancy array (row = y, col = x).

    cells: int8 OccupancyGrid values (-1 unknown, 0 free, 100 occupied).
    origin_xy: world position of the lower-left corner of cell (0, 0).
    Returns passages sorted narrowest first.
    """
    params = params or PassageParams()
    cells = np.asarray(cells)
    width, ends, free = neck_widths(cells, resolution, params)
    neck = np.isfinite(width)
    if not neck.any():
        return []
    walls = _walls(cells, params, resolution)
    clearance = (ndimage.distance_transform_edt(~walls) - 0.5) * resolution  # to wall faces
    ox, oy = origin_xy

    def world(rows, cols):
        return np.column_stack([ox + (np.asarray(cols) + 0.5) * resolution,
                                oy + (np.asarray(rows) + 0.5) * resolution])

    groups, count = ndimage.label(ndimage.binary_dilation(neck, iterations=1),
                                  structure=np.ones((3, 3), dtype=bool))
    groups = np.where(neck, groups, 0)
    reach = params.approach / resolution
    passages = []
    for label, region in enumerate(ndimage.find_objects(groups), start=1):
        if region is None:
            continue
        rows, cols = np.nonzero(groups[region] == label)
        if not len(rows):
            continue
        rows, cols = rows + region[0].start, cols + region[1].start
        best = int(np.argmin(width[rows, cols]))
        r, c = rows[best], cols[best]
        r1, c1, r2, c2 = ends[:, r, c].astype(float)
        across = np.array([r2 - r1, c2 - c1])
        axis = np.array([-across[1], across[0]]) / max(np.hypot(*across), 1e-9)
        if not all(_free_near(free, r + s * reach * axis[0], c + s * reach * axis[1])
                   for s in (-1, 1)):
            continue                     # dead end on one side: a niche, not a passage
        w = float(width[r, c])
        if not _bottleneck(free | (cells < 0), clearance, r, c, axis,
                           (w - params.width_correction) / 2 + resolution,
                           params.detour / resolution):
            continue                     # a wider way round nearby: just a gap
        # Wall faces: move each wall cell centre half a cell towards the other.
        p1, p2 = world([r1, r2], [c1, c2])
        direction = (p2 - p1) / max(np.hypot(*(p2 - p1)), 1e-9)
        p1, p2 = p1 + direction * resolution / 2, p2 - direction * resolution / 2
        narrow_mask = width[rows, cols] < params.required_width
        narrow = world(rows[narrow_mask], cols[narrow_mask])
        passages.append(Passage(
            width=round(w, 3), center=tuple((p1 + p2) / 2), ends=(tuple(p1), tuple(p2)),
            ok=w >= params.required_width, narrow=narrow,
            narrow_length=_stretch_length(narrow, resolution)))
    passages.sort(key=lambda passage: passage.width)
    return passages


def _bottleneck(open_, clearance, r, c, axis, need, reach):
    """True unless open space wider than the neck joins its two sides nearby.

    open_ is free or unknown: a map being built has unexplored patches, and
    they must not turn a gap beside an obstacle into a false bottleneck.

    `wide` cells have at least `need` metres to the nearest wall face. The
    line across the neck splits a window of +-reach cells into the two sides
    of the passage. If one connected wide region has cells on both sides,
    there is a way round within the window (a bollard in an open corridor);
    otherwise the neck is a bottleneck (a door between two rooms).
    """
    reach = int(math.ceil(reach))
    rows, cols = open_.shape
    r0, r1 = max(0, r - reach), min(rows, r + reach + 1)
    c0, c1 = max(0, c - reach), min(cols, c + reach + 1)
    wide = open_[r0:r1, c0:c1] & (clearance[r0:r1, c0:c1] >= need)
    labels, _ = ndimage.label(wide, structure=np.ones((3, 3), dtype=bool))
    rr, cc = np.indices(wide.shape)
    along = (rr + r0 - r) * axis[0] + (cc + c0 - c) * axis[1]
    ahead = set(np.unique(labels[wide & (along >= 1)]))
    behind = set(np.unique(labels[wide & (along <= -1)]))
    return not (ahead & behind)


def _free_near(free, r, c):
    r, c = int(round(r)), int(round(c))
    window = free[max(0, r - 1):r + 2, max(0, c - 1):c + 2]
    return window.size > 0 and bool(window.any())


def _stretch_length(xy, resolution):
    """Length of a band of centre-line cells: its longest extent, at least one cell."""
    if not len(xy):
        return 0.0
    if len(xy) == 1:
        return resolution
    centred = xy - xy.mean(axis=0)
    _, _, axes = np.linalg.svd(centred, full_matrices=False)
    along = centred @ axes[0]
    return float(along.max() - along.min() + resolution)


def grid_passages(grid, params=None):
    """find_passages() for a nav_msgs/OccupancyGrid (unrotated origin)."""
    info = grid.info
    q = info.origin.orientation
    if abs(2.0 * (q.w * q.z + q.x * q.y)) > 1e-6:
        raise ValueError('rotated occupancy grid origins are not supported')
    cells = np.asarray(grid.data, dtype=np.int8).reshape(info.height, info.width)
    return find_passages(cells, info.resolution,
                         (info.origin.position.x, info.origin.position.y), params)


def summary(passages):
    failing = [p for p in passages if not p.ok]
    if not passages:
        return 'no passages narrower than the check limit'
    text = f'{len(passages)} passages checked, {len(failing)} narrower than required'
    if failing:
        text += ': ' + ', '.join(f'{p.width:.2f} m at ({p.center[0]:.1f}, {p.center[1]:.1f})'
                                 for p in failing[:5])
    return text


FAIL_RGB = (230, 20, 20)       # red: narrower than required
OK_RGB = (40, 140, 255)        # blue: measured and wide enough


def write_csv(path, passages, required_width):
    with open(path, 'w', newline='', encoding='utf-8') as file:
        writer = csv.writer(file)
        writer.writerow(('id', 'status', 'width_m', 'required_m', 'x_m', 'y_m',
                         'wall1_x_m', 'wall1_y_m', 'wall2_x_m', 'wall2_y_m',
                         'narrow_length_m'))
        for index, p in enumerate(passages, start=1):
            (x1, y1), (x2, y2) = p.ends
            writer.writerow((index, 'ok' if p.ok else 'TOO NARROW', f'{p.width:.2f}',
                             f'{required_width:.2f}', f'{p.center[0]:.2f}', f'{p.center[1]:.2f}',
                             f'{x1:.2f}', f'{y1:.2f}', f'{x2:.2f}', f'{y2:.2f}',
                             f'{p.narrow_length:.2f}'))


def _font(size):
    from PIL import ImageFont
    for name in ('DejaVuSans-Bold.ttf', '/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf'):
        try:
            return ImageFont.truetype(name, size)
        except OSError:
            continue
    return ImageFont.load_default()


def _label(draw, xy, text, colour, font):
    """Text on a white box (Pillow 9.0: textsize works with every font)."""
    w, h = draw.textsize(text, font=font)
    x, y = xy
    draw.rectangle((x - 3, y - 2, x + w + 3, y + h + 3), fill=(255, 255, 255))
    draw.text((x, y), text, fill=colour, font=font)


def render_png(path, cells, resolution, origin_xy, passages, required_width, max_side=2400):
    """The map with every checked passage: red = too narrow, blue = ok."""
    from PIL import Image, ImageDraw
    cells = np.asarray(cells)
    rgb = np.full(cells.shape + (3,), 205, dtype=np.uint8)        # unknown: grey
    rgb[(cells >= 0) & (cells < 65)] = 255                        # free: white
    rgb[cells >= 65] = 0                                          # occupied: black
    scale = max(1, min(6, max_side // max(cells.shape)))
    image = Image.fromarray(rgb[::-1]).resize(
        (cells.shape[1] * scale, cells.shape[0] * scale),
        getattr(Image, 'Resampling', Image).NEAREST)               # Pillow 9.0 has no Resampling
    draw = ImageDraw.Draw(image)
    font = _font(max(12, 5 * scale))
    height = cells.shape[0]

    def pixel(x, y):
        return ((x - origin_xy[0]) / resolution * scale,
                (height - (y - origin_xy[1]) / resolution) * scale)

    for p in sorted(passages, key=lambda p: not p.ok):          # red drawn on top
        colour = OK_RGB if p.ok else FAIL_RGB
        if p.narrow is not None:
            for x, y in p.narrow:
                px, py = pixel(x, y)
                draw.ellipse((px - scale, py - scale, px + scale, py + scale), fill=colour)
        line = max(2, scale) if p.ok else max(3, 2 * scale)
        draw.line([pixel(*p.ends[0]), pixel(*p.ends[1])], fill=colour, width=line)
        cx, cy = pixel(*p.center)
        _label(draw, (cx + 2 * scale, cy - 3 * scale), f'{p.width:.2f} m', colour, font)
    failing = sum(not p.ok for p in passages)
    _label(draw, (8, 8), f'red: narrower than {required_width:.2f} m ({failing})    '
                         f'blue: ok ({len(passages) - failing})', (0, 0, 0), font)
    image.save(path, format='PNG')   # path may be a temporary name


def load_map_yaml(path):
    """(cells, resolution, origin_xy) from a nav2 map.yaml + image (trinary mode)."""
    import yaml
    from pathlib import Path
    from PIL import Image
    path = Path(path)
    meta = yaml.safe_load(path.read_text(encoding='utf-8'))
    if abs(float(meta['origin'][2])) > 1e-6:
        raise ValueError('rotated map origins are not supported')
    image = np.asarray(Image.open(path.parent / meta['image']).convert('L'), dtype=float)
    occupancy = (255.0 - image) / 255.0 if not int(meta.get('negate', 0)) else image / 255.0
    cells = np.full(image.shape, -1, dtype=np.int8)
    cells[occupancy >= float(meta.get('occupied_thresh', 0.65))] = 100
    cells[occupancy <= float(meta.get('free_thresh', 0.196))] = 0
    return cells[::-1], float(meta['resolution']), tuple(float(v) for v in meta['origin'][:2])


def main(argv=None):
    import argparse
    from pathlib import Path
    parser = argparse.ArgumentParser(
        description='Check the clear width of passages, hallways and doorways in a saved '
                    'map (nav2 map.yaml). Writes <map>_passages.csv and <map>_passages.png '
                    '(red: too narrow, blue: ok) next to the map.')
    parser.add_argument('map_yaml')
    parser.add_argument('--required', type=float, default=0.90,
                        help='minimum clear width in metres (default 0.90)')
    parser.add_argument('--check-max', type=float, default=1.60,
                        help='report necks narrower than this (default 1.60 m)')
    parser.add_argument('--correction', type=float, default=0.10,
                        help='metres added to every width: SLAM/scan maps draw walls thick '
                             '(default 0.10; use 0 for an exact map)')
    args = parser.parse_args(argv)
    params = PassageParams(required_width=args.required, check_max=args.check_max,
                           width_correction=args.correction)
    cells, resolution, origin = load_map_yaml(args.map_yaml)
    passages = find_passages(cells, resolution, origin, params)
    stem = Path(args.map_yaml).with_suffix('')
    write_csv(f'{stem}_passages.csv', passages, args.required)
    render_png(f'{stem}_passages.png', cells, resolution, origin, passages, args.required)
    for index, p in enumerate(passages, start=1):
        status = 'ok        ' if p.ok else 'TOO NARROW'
        print(f'{index:3d}  {status}  {p.width:.2f} m  at ({p.center[0]:.2f}, {p.center[1]:.2f})')
    print(summary(passages))
    print(f'Wrote {stem}_passages.csv and {stem}_passages.png')
    return 1 if any(not p.ok for p in passages) else 0
