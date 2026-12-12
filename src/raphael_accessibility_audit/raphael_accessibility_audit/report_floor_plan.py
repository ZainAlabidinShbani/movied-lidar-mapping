"""Draw map-local overlays from survey-frame coordinates."""

from itertools import product
from math import cos, sin

from matplotlib.backends.backend_agg import FigureCanvasAgg
from matplotlib.colors import ListedColormap
from matplotlib.figure import Figure
from matplotlib.lines import Line2D
import numpy as np

from .report_data import STATUS_LABEL


COLORS = {'pass': '#176548', 'fail': '#a52635', 'review': '#8b5006',
          'unknown': '#526174', 'not_applicable': '#5c4d81'}


def map_xy(xy, origin):
    x, y, yaw = origin
    c, s = cos(yaw), sin(yaw)
    inverse_rotation = np.array([[c, s], [-s, c]])
    return (np.asarray(xy) - [x, y]) @ inverse_rotation.T


def place_labels(anchors, bounds, spacing):
    """Reserve nonoverlapping positions in rendered pixels, including co-located pins."""
    low, high = map(np.asarray, bounds)
    used = {}
    positions = []
    neighborhoods = tuple(product((-1, 0, 1), repeat=2))
    for anchor in anchors:
        base = np.clip(anchor, low, high)
        position = None
        rings = int(np.ceil(np.max(high - low) / spacing)) + 1
        for radius in range(rings):
            offsets = [(0, 0)] if radius == 0 else (
                (x, y) for x in range(-radius, radius + 1)
                for y in range(-radius, radius + 1) if max(abs(x), abs(y)) == radius)
            for offset in sorted(offsets, key=lambda offset: offset[0]**2 + offset[1]**2):
                point = base + np.array(offset) * spacing
                if (point < low).any() or (point > high).any():
                    continue
                cell = tuple(np.floor(point / spacing).astype(int))
                if any(np.linalg.norm(point - other) < spacing - 0.1
                       for dx, dy in neighborhoods
                       for other in used.get((cell[0] + dx, cell[1] + dy), ())):
                    continue
                used.setdefault(cell, []).append(point)
                position = point
                break
            if position is not None:
                break
        positions.append(position if position is not None else base)
    return positions


def draw_floor_plan(path, grid, route, findings, dpi=250):
    width = grid.cells.shape[1] * grid.resolution
    height = grid.cells.shape[0] * grid.resolution
    trajectory = map_xy(route[:, :2], grid.origin)
    locations = map_xy([(row['x'], row['y']) for row in findings], grid.origin) if findings else np.empty((0, 2))
    extents = np.vstack((trajectory, locations, [[0.0, 0.0], [width, height]]))
    low, high = extents.min(axis=0), extents.max(axis=0)
    span = high - low
    # Reserve room for captions even when a site map is a very narrow corridor.
    padding = np.maximum(0.35, np.maximum(span * 0.065, max(span) * 0.06))
    figure = Figure(figsize=(13, 8), dpi=dpi, facecolor='white')
    FigureCanvasAgg(figure)
    axis = figure.add_axes([0.085, 0.19, 0.86, 0.76])
    cells = np.where(grid.cells < 0, 0, np.where(grid.cells >= 65, 2, 1))
    axis.imshow(cells, origin='lower', extent=(0, width, 0, height), interpolation='nearest',
                cmap=ListedColormap(['#dce4ec', '#f7fafc', '#334357']), vmin=0, vmax=2)
    axis.plot(*trajectory.T, color='#1464a0', linewidth=2, zorder=3)
    axis.scatter(*trajectory[[0, -1]].T, color='#1464a0', edgecolors='white', s=32, zorder=4)
    axis.set(xlim=(low[0] - padding[0], high[0] + padding[0]),
             ylim=(low[1] - padding[1], high[1] + padding[1]),
             xlabel='Map grid X (m)', ylabel='Map grid Y (m)', aspect='equal')
    axis.spines[['top', 'right']].set_visible(False)
    axis.tick_params(labelsize=9)

    figure.canvas.draw()
    bbox = axis.get_window_extent()
    # Use the same physical label size at different raster resolutions.
    spacing = (22 if len(findings) < 150 else 16) * dpi / 72
    inset = spacing * 0.54
    bounds = ((bbox.x0 + inset, bbox.y0 + inset), (bbox.x1 - inset, bbox.y1 - inset))
    anchors = axis.transData.transform(locations)
    labels = axis.transData.inverted().transform(place_labels(anchors, bounds, spacing)) if findings else []
    for index, (row, anchor, label) in enumerate(zip(findings, locations, labels), 1):
        color = COLORS[row['pass_fail']]
        axis.plot([anchor[0], label[0]], [anchor[1], label[1]], color=color, alpha=0.8,
                  linewidth=0.7, zorder=5)
        axis.plot(*anchor, '.', color=color, markersize=3, zorder=6)
        axis.scatter(*label, color=color, edgecolors='white', linewidths=0.8,
                     s=(spacing * 72 / dpi * 0.88)**2, zorder=7)
        axis.text(*label, str(index), color='white', fontsize=7 if len(findings) < 150 else 5.5,
                  fontweight='bold', ha='center', va='center', zorder=8)
    handles = [
        Line2D([], [], color='#1464a0', linewidth=2, label='Robot trajectory'),
        *[Line2D([], [], color=color, marker='o', linestyle='', markersize=7, label=STATUS_LABEL[status])
          for status, color in COLORS.items()],
    ]
    figure.legend(handles=handles, loc='lower center', ncol=6, frameon=False, fontsize=9)
    figure.savefig(path, dpi=dpi, facecolor='white')
