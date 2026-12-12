"""Geometric object detection in a LiDAR cloud: floor removal, clustering, boxes.

This finds and measures *things that stick out of the floor*. It does not
recognise what they are; the class is a coarse size category:

    wall           long and thin (at least structure_length, at most wall_width)
    structure      other long or tall and wide things: shelves, cabinets, columns
    person-sized   0.25-1.0 m footprint and 1.0-2.1 m tall
    low obstacle   below 0.25 m: thresholds, cables, low steps (trip hazards)
    obstacle       everything else (furniture, boxes, carts, ...)

Pipeline (all points in a gravity-aligned fixed frame, z up, floor near z=0):
1. Local ground: a low quantile of z per ground cell (not the minimum: glossy
   floors return a few mirror points below the floor), only for cells with
   enough points and within max_ground_drop .. max_ground_rise of the nominal
   floor; then a low percentile over a neighbourhood of cells (robust to a
   single bad cell, unlike the minimum), so object tops take the floor next
   to them and gentle ramps keep working. Where no plausible
   ground is nearby, the nominal floor height is used instead.
2. Obstacle points: higher than local ground + ground_tolerance and lower
   than local ground + max_height (drops the ceiling).
3. Clusters: 8-connected components of occupied cells on a fine 2D grid.
4. Each cluster gets an oriented footprint box (PCA in x/y), its height
   above local ground, its distance to the robot and a size class.
5. ObjectTracker (optional, used by the node) matches objects from frame to
   frame: stable ids, an object is shown only after min_hits frames (drops
   one-frame noise) and stays shown through up to max_missed missed frames
   (the sparse Livox pattern misses small objects now and then; without
   this, boxes blink). Each frame's
   one-frame noise), boxes are smoothed and the class is a majority vote over
   recent frames, so labels don't flicker.

Field of view: a LiDAR only sees up to sensor_height + d * tan(fov_up) at
horizontal distance d. Raphael's Livox units are mounted upside down at
0.27 m, so their highest ray is about 7 degrees above horizontal. A cluster
with a point within top_margin of that limit has top_visible = False: its
height is a lower bound, and classes that need the true height (low
obstacle, person-sized) are not assigned. Its class_id gets '/top-hidden'.
The defaults (fov_up_deg = 90) disable the check.
"""

from collections import Counter, deque
from dataclasses import dataclass, field, replace
import math

import numpy as np
from scipy import ndimage


@dataclass
class DetectionParams:
    ground_cell: float = 0.25        # m, cell for the local ground estimate
    ground_window: int = 5           # cells; neighbourhood for the local minimum
    ground_tolerance: float = 0.08   # m above local ground still counts as floor
    floor_z: float = 0.0             # nominal floor height in the fixed frame
    max_ground_rise: float = 0.30    # local ground above floor_z beyond this is not ground
    max_ground_drop: float = 0.35    # ... and below floor_z beyond this (reflections)
    ground_quantile: float = 0.1     # per-cell ground = this quantile of z
    ground_min_points: int = 4       # sparser cells give no ground estimate
    ground_window_percentile: float = 20.0  # over the ground_window neighbourhood
    max_height: float = 2.2          # m above ground; higher points are ceiling
    cluster_cell: float = 0.10       # m, grid for connected components
    min_points: int = 12
    max_range: float = 8.0           # m from the robot
    low_height: float = 0.25
    structure_length: float = 2.0
    wall_width: float = 0.40         # a structure at most this thick is a wall
    sensor_height: float = 0.0       # LiDAR height above floor_z
    fov_up_deg: float = 90.0         # highest ray above horizontal (90 = no limit)
    top_margin: float = 0.05


@dataclass
class DetectedObject:
    label: str
    center: np.ndarray        # x, y, z of the box centre (fixed frame)
    size: np.ndarray          # length (along yaw), width, height
    yaw: float
    ground_z: float
    distance: float           # horizontal, robot origin to the nearest point
    points: int
    score: float
    top_visible: bool = True
    indices: np.ndarray = field(repr=False, default=None)
    track_id: int = -1        # stable across frames when tracked, else -1

    @property
    def class_id(self):
        return self.label if self.top_visible else f'{self.label}/top-hidden'


def local_ground(points, params):
    """Ground height under every point."""
    xy = points[:, :2]
    origin = xy.min(axis=0)
    cells = np.floor((xy - origin) / params.ground_cell).astype(np.int64)
    shape = tuple(cells.max(axis=0) + 1)
    flat = np.ravel_multi_index((cells[:, 0], cells[:, 1]), shape)
    order = np.lexsort((points[:, 2], flat))      # by cell, then by z
    counts = np.bincount(flat, minlength=shape[0] * shape[1])
    starts = np.concatenate(([0], np.cumsum(counts)[:-1]))
    occupied = np.flatnonzero(counts >= params.ground_min_points)
    pick = starts[occupied] + np.floor(params.ground_quantile *
                                       (counts[occupied] - 1)).astype(np.int64)
    cell_ground = np.full(shape[0] * shape[1], np.inf)
    cell_ground[occupied] = points[order[pick], 2]
    plausible = ((cell_ground >= params.floor_z - params.max_ground_drop) &
                 (cell_ground <= params.floor_z + params.max_ground_rise))
    cell_ground[~plausible] = np.inf
    ground = ndimage.percentile_filter(cell_ground.reshape(shape),
                                       params.ground_window_percentile,
                                       size=params.ground_window, mode='constant', cval=np.inf)
    under = ground[cells[:, 0], cells[:, 1]]
    return np.where(np.isfinite(under), under, params.floor_z)


def obstacle_mask(points, params, ground=None):
    if ground is None:
        ground = local_ground(points, params)
    rise = points[:, 2] - ground
    return (rise > params.ground_tolerance) & (rise < params.max_height)


def cluster_labels(xy, params):
    """Connected-component label per point (1..n) on an 8-connected occupancy grid."""
    origin = xy.min(axis=0)
    cells = np.floor((xy - origin) / params.cluster_cell).astype(np.int64)
    shape = tuple(cells.max(axis=0) + 1)
    occupied = np.zeros(shape, dtype=bool)
    occupied[cells[:, 0], cells[:, 1]] = True
    labels, count = ndimage.label(occupied, structure=np.ones((3, 3), dtype=bool))
    return labels[cells[:, 0], cells[:, 1]], count


def oriented_footprint(xy):
    """(centre_xy, length, width, yaw) of a PCA-aligned box around xy points."""
    mean = xy.mean(axis=0)
    if len(xy) < 3:
        return mean, 0.0, 0.0, 0.0
    eigvals, eigvecs = np.linalg.eigh(np.cov((xy - mean).T))
    major = eigvecs[:, int(np.argmax(eigvals))]
    yaw = math.atan2(major[1], major[0])
    axes = np.array([[math.cos(yaw), math.sin(yaw)], [-math.sin(yaw), math.cos(yaw)]])
    local = (xy - mean) @ axes.T
    lo, hi = local.min(axis=0), local.max(axis=0)
    centre = mean + ((lo + hi) / 2.0) @ axes
    length, width = hi - lo
    return centre, float(length), float(width), yaw


def classify(length, width, height, params, top_visible=True):
    if length >= params.structure_length:
        return 'wall' if width <= params.wall_width else 'structure'
    if height >= 1.8 and length >= 1.2:
        return 'structure'
    if not top_visible:
        return 'obstacle'  # true height unknown: at least `height`
    if height < params.low_height:
        return 'low obstacle'
    if 1.0 <= height <= 2.1 and 0.25 <= length <= 1.0 and width <= 0.8:
        return 'person-sized'
    return 'obstacle'


def detect_objects(points, robot_xy, params=None):
    """Detect objects in an (N, 3) gravity-aligned cloud.

    Returns (objects sorted by distance, boolean mask of obstacle points).
    """
    params = params or DetectionParams()
    points = np.asarray(points, dtype=np.float64)
    mask = np.zeros(len(points), dtype=bool)
    if len(points) < params.min_points:
        return [], mask
    robot_xy = np.asarray(robot_xy, dtype=np.float64)
    in_range = np.hypot(*(points[:, :2] - robot_xy).T) <= params.max_range
    candidates = np.flatnonzero(in_range)
    if len(candidates) < params.min_points:
        return [], mask
    subset = points[candidates]
    ground = local_ground(subset, params)
    above = obstacle_mask(subset, params, ground)
    obstacle_idx = candidates[above]
    mask[obstacle_idx] = True
    if len(obstacle_idx) < params.min_points:
        return [], mask
    obstacle = points[obstacle_idx]
    obstacle_ground = ground[above]
    labels, count = cluster_labels(obstacle[:, :2], params)
    order = np.argsort(labels, kind='stable')
    bounds = np.searchsorted(labels[order], np.arange(1, count + 2))
    objects = []
    for label in range(count):
        members = order[bounds[label]:bounds[label + 1]]
        if len(members) < params.min_points:
            continue
        cluster = obstacle[members]
        centre_xy, length, width, yaw = oriented_footprint(cluster[:, :2])
        base = float(np.min(obstacle_ground[members]))
        top = float(np.max(cluster[:, 2]))
        height = top - base
        ranges = np.hypot(*(cluster[:, :2] - robot_xy).T)
        distance = float(np.min(ranges))
        visible = True
        if params.fov_up_deg < 89.9:
            ceiling = (params.floor_z + params.sensor_height +
                       ranges * math.tan(math.radians(params.fov_up_deg)))
            visible = not np.any(cluster[:, 2] >= ceiling - params.top_margin)
        objects.append(DetectedObject(
            label=classify(length, width, height, params, visible), top_visible=visible,
            center=np.array([centre_xy[0], centre_xy[1], base + height / 2.0]),
            size=np.array([max(length, params.cluster_cell), max(width, params.cluster_cell),
                           height]),
            yaw=yaw, ground_z=base, distance=distance, points=len(members),
            score=min(1.0, len(members) / 100.0), indices=obstacle_idx[members]))
    objects.sort(key=lambda obj: obj.distance)
    return objects, mask


def describe(obj):
    length, width, height = obj.size
    tall = f'{height:.2f}' if obj.top_visible else f'≥{height:.2f}'
    name = f'#{obj.track_id} {obj.label}' if obj.track_id >= 0 else obj.label
    return f'{name} {length:.2f}×{width:.2f}×{tall} m, {obj.distance:.1f} m'


@dataclass
class TrackerParams:
    gate: float = 0.6            # m; max centre jump between frames (grows with object size)
    min_hits: int = 3            # frames an object must be seen before it is reported
    max_missed: int = 3          # frames a reported object stays shown (and keeps its id) unseen
    smoothing: float = 0.5       # weight of the new measurement (1 = no smoothing)
    label_history: int = 8       # frames in the class vote


NEEDS_TOP = ('person-sized', 'low obstacle')   # classes that need the true height


@dataclass
class _Track:
    track_id: int
    obj: DetectedObject
    labels: deque
    visible: deque = None        # recent top_visible flags, voted like the class
    shown_label: str = None      # label last reported (the vote is sticky)
    hits: int = 1
    missed: int = 0


class ObjectTracker:
    """Frame-to-frame association of detections (greedy nearest centre)."""

    def __init__(self, params=None):
        self.params = params or TrackerParams()
        self.tracks = []
        self.next_id = 1

    def reset(self):
        self.tracks = []

    def _gate(self, track, obj):
        reach = 0.5 * max(track.obj.size[0], obj.size[0])
        return max(self.params.gate, reach)

    def update(self, objects):
        """Match objects to tracks; return confirmed objects with track_id set."""
        p = self.params
        pairs = []
        for t_index, track in enumerate(self.tracks):
            for o_index, obj in enumerate(objects):
                gap = float(np.hypot(*(track.obj.center[:2] - obj.center[:2])))
                if gap <= self._gate(track, obj):
                    pairs.append((gap, t_index, o_index))
        pairs.sort()
        used_tracks, used_objects, updated = set(), set(), []
        for _, t_index, o_index in pairs:
            if t_index in used_tracks or o_index in used_objects:
                continue
            used_tracks.add(t_index)
            used_objects.add(o_index)
            track, obj = self.tracks[t_index], objects[o_index]
            a = p.smoothing
            centre = a * obj.center + (1.0 - a) * track.obj.center
            size = a * obj.size + (1.0 - a) * track.obj.size
            track.labels.append(obj.label)
            track.visible.append(obj.top_visible)
            track.hits += 1
            track.missed = 0
            track.obj = replace(obj, center=centre, size=size)
            updated.append(track)
        for t_index, track in enumerate(self.tracks):
            if t_index not in used_tracks:
                track.missed += 1
                if track.missed <= p.max_missed:
                    updated.append(track)
        for o_index, obj in enumerate(objects):
            if o_index not in used_objects:
                updated.append(_Track(self.next_id, obj,
                                      deque([obj.label], maxlen=p.label_history),
                                      deque([obj.top_visible], maxlen=p.label_history)))
                self.next_id += 1
        self.tracks = updated

        confirmed = []
        for track in self.tracks:
            if track.hits < p.min_hits:
                continue                     # not confirmed yet; a missed one is kept below
            votes = Counter(track.labels)
            best = max(votes.values())
            # Majority class; on a tie the most recent one wins. Once shown, a
            # label changes only when another one has strictly more votes, so
            # borderline objects (a 0.4 m thick wall, a cluster that splits)
            # don't flip back and forth.
            label = next(lab for lab in reversed(track.labels) if votes[lab] == best)
            if track.shown_label is not None and votes[track.shown_label] >= best:
                label = track.shown_label
            track.shown_label = label
            # Objects near the field-of-view limit flip between seen-whole and
            # top-hidden from frame to frame: vote that too (ties: hidden).
            visible = sum(track.visible) * 2 > len(track.visible)
            if label in NEEDS_TOP and not visible:
                label = 'obstacle'
            coasting = track.missed > 0      # not seen this frame: last box, no points
            confirmed.append(replace(
                track.obj, label=label, top_visible=visible, track_id=track.track_id,
                indices=None if coasting else track.obj.indices,
                score=min(1.0, track.hits / (p.min_hits + 3.0))))
        confirmed.sort(key=lambda obj: obj.distance)
        return confirmed
