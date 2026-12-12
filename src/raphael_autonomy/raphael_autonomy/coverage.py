"""Choose a reachable, observed-free viewpoint at the edge of a survey gap."""

from collections import deque
from dataclasses import dataclass

import numpy as np


@dataclass(frozen=True)
class CoverageTarget:
    row: int
    column: int
    heading: float
    path_cells: int


def choose_target(navigation, surveyed, in_scope, start, excluded=()):
    """Use a footprint-filtered Nav2 traversability mask and aligned survey masks.

    All inputs are in grid coordinates. The returned heading points towards an
    unsurveyed 4-neighbor. The heading relative to map requires the grid origin yaw.
    """
    navigation = np.asarray(navigation, dtype=bool)
    surveyed = np.asarray(surveyed, dtype=bool)
    in_scope = np.asarray(in_scope, dtype=bool)
    if navigation.ndim != 2 or navigation.shape != surveyed.shape or surveyed.shape != in_scope.shape:
        raise ValueError('expected aligned 2D navigation, survey and scope masks')
    rows, cols = navigation.shape
    row, col = start
    if not (0 <= row < rows and 0 <= col < cols and navigation[row, col]):
        return None

    gap = in_scope & ~surveyed
    excluded = set(excluded)
    visited = np.zeros(navigation.shape, dtype=bool)
    visited[start] = True
    queue = deque([(row, col, 0)])
    neighbors = ((0, 1, 0.0), (1, 0, np.pi / 2), (0, -1, np.pi), (-1, 0, -np.pi / 2))
    while queue:
        row, col, distance = queue.popleft()
        for dr, dc, heading in neighbors:
            nr, nc = row + dr, col + dc
            if not (0 <= nr < rows and 0 <= nc < cols):
                continue
            if gap[nr, nc] and in_scope[row, col] and (row, col) not in excluded:
                return CoverageTarget(row, col, heading, distance)
            if navigation[nr, nc] and not visited[nr, nc]:
                visited[nr, nc] = True
                queue.append((nr, nc, distance + 1))
    return None
