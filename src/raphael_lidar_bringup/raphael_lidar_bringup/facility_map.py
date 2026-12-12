"""Complex multi-zone 3D architectural facility map and continuous patrol route."""

from dataclasses import dataclass
import math

import numpy as np


CEILING_Z = 2.90


@dataclass(frozen=True)
class Box:
    """Axis-aligned 3D solid [xmin, ymin, zmin] to [xmax, ymax, zmax]."""
    xmin: float
    ymin: float
    zmin: float
    xmax: float
    ymax: float
    zmax: float


@dataclass(frozen=True)
class RotatedBox:
    """Yaw-rotated 3D solid centered at (cx, cy) spanning [zmin, zmax]."""
    cx: float
    cy: float
    half_x: float
    half_y: float
    zmin: float
    zmax: float
    yaw: float


@dataclass(frozen=True)
class Cylinder:
    """Vertical cylinder centered at (cx, cy) spanning [zmin, zmax]."""
    cx: float
    cy: float
    radius: float
    zmin: float
    zmax: float


@dataclass(frozen=True)
class Ramp:
    """Axis-aligned sloped slab rising from z0 at y0 to z1 at y1 (or along x)."""
    xmin: float
    ymin: float
    xmax: float
    ymax: float
    z_start: float
    z_end: float
    axis: str = 'y'


def _wall_x(x, y0, y1, thickness=0.22, z0=0.0, z1=CEILING_Z):
    half = thickness / 2.0
    return Box(x - half, min(y0, y1), z0, x + half, max(y0, y1), z1)


def _wall_y(y, x0, x1, thickness=0.22, z0=0.0, z1=CEILING_Z):
    half = thickness / 2.0
    return Box(min(x0, x1), y - half, z0, max(x0, x1), y + half, z1)


def _table(cx, cy, length_x, width_y, height=0.76, thickness=0.05, leg=0.07):
    hx, hy = length_x / 2.0, width_y / 2.0
    boxes = [Box(cx - hx, cy - hy, height - thickness, cx + hx, cy + hy, height)]
    inset_x, inset_y = hx - leg, hy - leg
    for sx in (-1.0, 1.0):
        for sy in (-1.0, 1.0):
            lx = cx + sx * inset_x
            ly = cy + sy * inset_y
            boxes.append(Box(lx - leg / 2, ly - leg / 2, 0.0,
                             lx + leg / 2, ly + leg / 2, height - thickness))
    return boxes


def _doorway_x(x, y_center, width, wall_thickness=0.22, header_z=2.12,
               leaf_angle=None, hinge_side=-1, swing_dir=1):
    """Build doorway jambs, overhead lintel, and optional angled door leaf along an X-normal wall."""
    half_w = width / 2.0
    half_t = wall_thickness / 2.0
    boxes = [
        # Overhead door header / lintel
        Box(x - half_t, y_center - half_w, header_z, x + half_t, y_center + half_w, CEILING_Z),
        # Jamb trims
        Box(x - half_t - 0.03, y_center - half_w - 0.05, 0.0,
            x + half_t + 0.03, y_center - half_w + 0.02, header_z),
        Box(x - half_t - 0.03, y_center + half_w - 0.02, 0.0,
            x + half_t + 0.03, y_center + half_w + 0.05, header_z),
    ]
    rotated = []
    if leaf_angle is not None:
        leaf_len = width - 0.08
        hinge_y = y_center + hinge_side * (half_w - 0.03)
        yaw = (-hinge_side) * math.pi / 2.0 + swing_dir * leaf_angle
        cx = x + (leaf_len / 2.0) * math.cos(yaw)
        cy = hinge_y + (leaf_len / 2.0) * math.sin(yaw)
        rotated.append(RotatedBox(cx, cy, leaf_len / 2.0, 0.025, 0.02, header_z - 0.03, yaw))
    return boxes, rotated


def _doorway_y(y, x_center, width, wall_thickness=0.22, header_z=2.12,
               leaf_angle=None, hinge_side=-1, swing_dir=1):
    """Build doorway jambs, overhead lintel, and optional angled door leaf along a Y-normal wall."""
    half_w = width / 2.0
    half_t = wall_thickness / 2.0
    boxes = [
        Box(x_center - half_w, y - half_t, header_z, x_center + half_w, y + half_t, CEILING_Z),
        Box(x_center - half_w - 0.05, y - half_t - 0.03, 0.0,
            x_center - half_w + 0.02, y + half_t + 0.03, header_z),
        Box(x_center + half_w - 0.02, y - half_t - 0.03, 0.0,
            x_center + half_w + 0.05, y + half_t + 0.03, header_z),
    ]
    rotated = []
    if leaf_angle is not None:
        leaf_len = width - 0.08
        hinge_x = x_center + hinge_side * (half_w - 0.03)
        base_yaw = 0.0 if hinge_side < 0 else math.pi
        yaw = base_yaw + swing_dir * leaf_angle
        cx = hinge_x + (leaf_len / 2.0) * math.cos(yaw)
        cy = y + (leaf_len / 2.0) * math.sin(yaw)
        rotated.append(RotatedBox(cx, cy, leaf_len / 2.0, 0.025, 0.02, header_z - 0.03, yaw))
    return boxes, rotated


def build_facility_geometry():
    """Return all static 3D primitives of the multi-zone architectural facility."""
    boxes = []
    rotated = []
    cylinders = []
    ramps = []

    # ------------------------------------------------------------------
    # 1. Outer Perimeter Envelope (26.0 m x 18.0 m)
    # ------------------------------------------------------------------
    boxes.extend([
        _wall_x(-13.0, -5.8, 9.0, thickness=0.26),     # West wall (chamfered SW)
        _wall_x(13.0, -9.0, 9.0, thickness=0.26),      # East wall
        _wall_y(9.0, -13.0, 13.0, thickness=0.26),     # North wall
        _wall_y(-9.0, -9.8, -1.6, thickness=0.26),     # South wall west of alcove
        _wall_y(-9.0, 0.4, 13.0, thickness=0.26),      # South wall east of alcove
        # Recessed South Utility Alcove
        _wall_x(-1.6, -9.8, -9.0, thickness=0.20),
        _wall_x(0.4, -9.8, -9.0, thickness=0.20),
        _wall_y(-9.8, -1.6, 0.4, thickness=0.22),
    ])
    # Architectural diagonal entrance chamfer at South-West Lobby (-13.0,-5.8) to (-9.8,-9.0)
    rotated.append(RotatedBox(-11.4, -7.4, 2.35, 0.13, 0.0, CEILING_Z, -math.pi / 4.0))

    # ------------------------------------------------------------------
    # 2. Interior Zone Partitions & Doorways
    # ------------------------------------------------------------------
    # Conference Suite South Wall (y = +2.2): doorway at x = -7.5, width = 1.6 m
    boxes.extend([
        _wall_y(2.2, -13.0, -8.3),
        _wall_y(2.2, -6.7, -2.0),
    ])
    db, dr = _doorway_y(2.2, -7.5, 1.6, leaf_angle=math.radians(88.0), hinge_side=1, swing_dir=-1)
    boxes.extend(db)
    rotated.extend(dr)

    # Central Spine West Wall (x = -2.0):
    #   Conference East Doorway at y = +7.3 (width 1.6 m)
    #   Atrium Archway at y = -0.2 (width 2.2 m)
    boxes.extend([
        _wall_x(-2.0, 8.1, 9.0),
        _wall_x(-2.0, 0.9, 6.5),
        _wall_x(-2.0, -5.8, -1.3),
    ])
    db, dr = _doorway_x(-2.0, 7.3, 1.6, leaf_angle=math.radians(84.0), hinge_side=1, swing_dir=1)
    boxes.extend(db)
    rotated.extend(dr)
    db, dr = _doorway_x(-2.0, -0.2, 2.2, header_z=2.35)
    boxes.extend(db)

    # Central Spine East Wall (x = +2.0):
    #   Lab West Doorway at y = +2.0 (width 1.8 m)
    #   South-East Archway at y = -3.8 (width 2.0 m)
    boxes.extend([
        _wall_x(2.0, 2.9, 9.0),
        _wall_x(2.0, -2.8, 1.1),
        _wall_x(2.0, -5.8, -4.8),
    ])
    db, dr = _doorway_x(2.0, 2.0, 1.8, leaf_angle=math.radians(84.0), hinge_side=-1, swing_dir=-1)
    boxes.extend(db)
    rotated.extend(dr)
    db, dr = _doorway_x(2.0, -3.8, 2.0, header_z=2.35)
    boxes.extend(db)

    # Robotics Lab South Wall (y = +1.0, x in [2.0, 13.0]): doorway at x = +6.5 (width 1.6 m)
    boxes.extend([
        _wall_y(1.0, 2.0, 5.7),
        _wall_y(1.0, 7.3, 13.0),
    ])
    db, dr = _doorway_y(1.0, 6.5, 1.6, leaf_angle=math.radians(85.0), hinge_side=1, swing_dir=1)
    boxes.extend(db)
    rotated.extend(dr)

    # South Service Corridor North Partition (y = -5.8, x in [-3.4, +4.2]):
    # Creates a distinct east-west service corridor with West Atrium return & East SE Hall opening
    boxes.extend([
        _wall_y(-5.8, -3.4, 4.2),
    ])
    # Corridor Structural Pinch / Pilaster protruding from y = -5.8 into corridor
    boxes.append(Box(-1.1, -6.28, 0.0, 0.1, -5.8, CEILING_Z))

    # ------------------------------------------------------------------
    # 3. Zone A: Atrium Reception, Columns & Lounge Furniture
    # ------------------------------------------------------------------
    # 4 Atrium Structural Pillars (0.44 m x 0.44 m)
    for cx, cy in ((-9.0, -1.6), (-5.0, -1.6), (-9.0, -5.0), (-5.0, -5.0)):
        boxes.append(Box(cx - 0.22, cy - 0.22, 0.0, cx + 0.22, cy + 0.22, CEILING_Z))

    # L-Shaped Reception Desk (half-height 1.05 m + transaction counter top)
    boxes.extend([
        Box(-7.9, -4.0, 0.0, -6.1, -3.35, 1.05),
        Box(-7.95, -4.05, 0.98, -6.05, -3.30, 1.07),
        Box(-6.65, -3.35, 0.0, -6.1, -2.4, 1.05),
    ])
    # Lounge Benches & Cylindrical Planters
    boxes.extend([
        Box(-12.3, -5.2, 0.0, -11.75, -2.6, 0.46),
        Box(-8.4, -8.55, 0.0, -5.6, -8.0, 0.46),
    ])
    for cx, cy in ((-4.1, -5.5), (-4.1, -1.0)):
        cylinders.append(Cylinder(cx, cy, 0.28, 0.0, 0.88))

    # ------------------------------------------------------------------
    # 4. Zone B: Conference Suite Table, Chairs & Media Wall
    # ------------------------------------------------------------------
    boxes.extend(_table(-7.5, 5.4, 3.3, 1.35, height=0.76))
    # Conference Chairs (low back + seat silhouettes around table)
    for cx in (-8.5, -7.5, -6.5):
        for cy, back_y in ((4.42, 4.22), (6.38, 6.58)):
            boxes.append(Box(cx - 0.22, cy - 0.20, 0.42, cx + 0.22, cy + 0.20, 0.48))
            boxes.append(Box(cx - 0.20, min(cy, back_y), 0.48, cx + 0.20, max(cy, back_y) + 0.06, 0.96))
            boxes.append(Box(cx - 0.04, cy - 0.04, 0.0, cx + 0.04, cy + 0.04, 0.42))
    # Credenza + Wall-mounted Display Screen on North Wall
    boxes.extend([
        Box(-8.8, 8.35, 0.0, -6.2, 8.88, 0.85),
        Box(-8.4, 8.78, 1.15, -6.6, 8.88, 2.08),
    ])

    # ------------------------------------------------------------------
    # 5. Zone C: Central Spine Protrusions & Overhead Ceiling Beams
    # ------------------------------------------------------------------
    # Wall-mounted ADA-style floating protrusions (fire cabinet + AED / wall console)
    boxes.extend([
        Box(-1.89, 2.6, 0.68, -1.55, 3.6, 1.65),    # West wall fire cabinet overhang
        Box(1.58, 4.2, 0.78, 1.89, 5.1, 1.72),      # East wall console overhang
        Box(-1.89, -4.4, 0.85, -1.62, -3.5, 1.80),  # South spine wall display
    ])
    # Overhead architectural structural ceiling beams across Spine & Atrium
    for by in (0.5, 3.8, 6.8):
        boxes.append(Box(-2.0, by - 0.14, 2.38, 2.0, by + 0.14, CEILING_Z))
    for bx in (-9.0, -5.0):
        boxes.append(Box(bx - 0.14, -5.8, 2.42, bx + 0.14, 2.1, CEILING_Z))

    # ------------------------------------------------------------------
    # 6. Zone D: Robotics & Server Lab (Racks, Workbench, Multi-Tier Shelving)
    # ------------------------------------------------------------------
    # 3 Compute / Server Racks in Central Bay (x in [5.5, 8.8], y in [3.7, 4.8])
    for rx0 in (5.5, 6.7, 7.9):
        boxes.append(Box(rx0, 3.75, 0.0, rx0 + 0.92, 4.75, 2.15))

    # North Lab Workbench (tabletop + under-bench clearance + monitor stand)
    boxes.extend(_table(7.3, 8.25, 5.2, 0.95, height=0.88))
    boxes.append(Box(6.8, 8.45, 0.88, 7.8, 8.65, 1.38))

    # Multi-tier Storage Shelving along East Wall (x in [12.05, 12.85], y in [2.6, 7.6])
    for sz in (0.40, 1.05, 1.70):
        boxes.append(Box(12.05, 2.6, sz, 12.85, 7.6, sz + 0.05))
    for sy in (2.62, 4.25, 5.90, 7.52):
        boxes.append(Box(12.05, sy, 0.0, 12.13, sy + 0.08, 2.05))
        boxes.append(Box(12.77, sy, 0.0, 12.85, sy + 0.08, 2.05))

    # ------------------------------------------------------------------
    # 7. Zone E: South-East ADA Ramp, Mezzanine & Slalom Inspection Area
    # ------------------------------------------------------------------
    # Sloped ADA ramp + raised platform along East wall (x in [9.6, 12.5])
    ramps.append(Ramp(9.6, -4.6, 12.5, -1.2, z_start=0.0, z_end=0.30, axis='y'))
    boxes.extend([
        Box(9.6, -7.8, 0.0, 12.5, -4.6, 0.30),     # Raised landing deck
        Box(9.55, -7.8, 0.0, 9.65, -1.2, 0.12),    # West safety curb
        Box(9.57, -7.8, 0.90, 9.63, -1.2, 0.96),   # Handrail top bar
    ])
    for py in (-7.6, -6.1, -4.6, -3.0, -1.4):
        boxes.append(Box(9.57, py - 0.03, 0.0, 9.63, py + 0.03, 0.96))

    # Slalom Pillars & Angled Acoustic Inspection Partition in SE Hall
    cylinders.extend([
        Cylinder(3.9, -2.3, 0.26, 0.0, CEILING_Z),
        Cylinder(3.9, -5.2, 0.26, 0.0, CEILING_Z),
    ])
    rotated.append(RotatedBox(6.8, -3.9, 1.15, 0.11, 0.0, 1.85, math.radians(28.0)))

    # ------------------------------------------------------------------
    # 8. Zone F: South Utility Bollards & Safety Cones/Posts
    # ------------------------------------------------------------------
    for bx, by in ((-2.0, -8.35), (0.8, -8.35), (4.6, -8.35)):
        cylinders.append(Cylinder(bx, by, 0.14, 0.0, 0.95))

    return tuple(boxes), tuple(rotated), tuple(cylinders), tuple(ramps)


FACILITY_BOXES, FACILITY_ROTATED, FACILITY_CYLINDERS, FACILITY_RAMPS = build_facility_geometry()

# Pre-packed float32 NumPy arrays for fast vectorized ray-box intersection.
_BOX_MIN = np.array([[b.xmin, b.ymin, b.zmin] for b in FACILITY_BOXES], dtype=np.float32)
_BOX_MAX = np.array([[b.xmax, b.ymax, b.zmax] for b in FACILITY_BOXES], dtype=np.float32)


# Architectural corridor & aisle stations measured by survey_report.py across the facility
FACILITY_STATIONS = (
    ('central_spine', 0.1, 5.6, 'x', 3.78),
    ('spine_protrusion', 0.1, 3.1, 'x', 3.44),
    ('lab_aisle', 10.6, 4.2, 'x', 3.23),
    ('south_pinch', -0.5, -7.2, 'y', 3.41),
    ('south_corridor', 3.0, -7.2, 'y', 2.96),
)


# Closed-loop patrol waypoints through all 6 facility zones (pure forward loop).
PATROL_WAYPOINTS = np.array([
    [-11.2, -3.5],   # Atrium West Walkway
    [-11.2, +0.6],   # Atrium NW Corner
    [-7.5, +0.6],    # Approach Conference Doorway
    [-7.5, +3.3],    # Enter Conference Room
    [-10.8, +3.3],   # West of Conference Table
    [-10.8, +7.3],   # Conference NW Corner
    [-3.8, +7.3],    # Conference NE -> East Doorway
    [+0.1, +7.3],    # Enter Central Spine North
    [+0.1, +2.0],    # Down Central Spine past protrusions
    [+3.9, +2.0],    # Enter Robotics & Server Lab
    [+3.9, +6.8],    # Lab West Aisle
    [+10.6, +6.8],   # Lab North Workbench
    [+10.6, +2.3],   # Lab East Aisle (Server Racks / Shelving)
    [+6.5, +2.3],    # Approach Lab South Doorway
    [+6.5, -1.5],    # Enter SE Hall
    [+8.5, -2.5],    # Pass angled acoustic wall & ADA ramp
    [+8.5, -7.2],    # SE Corner near Ramp Landing
    [-9.6, -7.2],    # South Service Corridor -> Atrium Return
    [-11.2, -5.6],   # Clear SW diagonal chamfer cleanly
], dtype=np.float64)


def _build_filleted_loop(waypoints, radius=0.65, samples_per_corner=10):
    """Build a smooth closed-loop polyline with circular corner fillets."""
    n = len(waypoints)
    pts = []
    for i in range(n):
        prev_pt = waypoints[(i - 1) % n]
        curr_pt = waypoints[i]
        next_pt = waypoints[(i + 1) % n]
        v_in = curr_pt - prev_pt
        v_out = next_pt - curr_pt
        len_in = float(np.linalg.norm(v_in))
        len_out = float(np.linalg.norm(v_out))
        u_in = v_in / len_in
        u_out = v_out / len_out
        dot = float(np.clip(np.dot(-u_in, u_out), -1.0, 1.0))
        angle = math.acos(dot)
        if angle > 0.99 * math.pi or angle < 0.02:
            pts.append(curr_pt)
            continue
        tan_half = math.tan((math.pi - angle) / 2.0)
        trim = min(radius * tan_half, 0.42 * len_in, 0.42 * len_out)
        r_eff = trim / max(tan_half, 1e-6)
        p_start = curr_pt - u_in * trim
        p_end = curr_pt + u_out * trim
        cross = u_in[0] * u_out[1] - u_in[1] * u_out[0]
        sign = 1.0 if cross >= 0.0 else -1.0
        normal_in = np.array([-sign * u_in[1], sign * u_in[0]])
        center = p_start + normal_in * r_eff
        a0 = math.atan2(p_start[1] - center[1], p_start[0] - center[0])
        a1 = math.atan2(p_end[1] - center[1], p_end[0] - center[0])
        da = a1 - a0
        while da > math.pi:
            da -= 2.0 * math.pi
        while da < -math.pi:
            da += 2.0 * math.pi
        for k in range(samples_per_corner + 1):
            a = a0 + da * (k / samples_per_corner)
            pts.append(center + r_eff * np.array([math.cos(a), math.sin(a)]))
    loop = np.asarray(pts, dtype=np.float64)
    diffs = np.roll(loop, -1, axis=0) - loop
    seg_lens = np.linalg.norm(diffs, axis=1)
    keep = seg_lens > 1e-4
    loop = loop[keep]
    diffs = np.roll(loop, -1, axis=0) - loop
    seg_lens = np.linalg.norm(diffs, axis=1)
    cum = np.concatenate(([0.0], np.cumsum(seg_lens)))
    return loop, diffs, seg_lens, cum


_LOOP_PTS, _LOOP_DIFFS, _LOOP_SEGS, _LOOP_CUM = _build_filleted_loop(PATROL_WAYPOINTS)
PATROL_LENGTH_M = float(_LOOP_CUM[-1])
_SEG_YAW = np.arctan2(_LOOP_DIFFS[:, 1], _LOOP_DIFFS[:, 0])
# Heading at each polyline vertex: halfway between the segments that meet there.
# Interpolating between vertex headings turns the robot smoothly through the
# fillets instead of snapping by the full chord angle at every sample.
_VERTEX_YAW = _SEG_YAW - 0.5 * np.angle(np.exp(1j * (_SEG_YAW - np.roll(_SEG_YAW, 1))))


def patrol_pose(distance_m):
    """Return (x, y, yaw) at arc-length distance_m along the continuous closed loop."""
    s = float(distance_m) % PATROL_LENGTH_M
    idx = int(np.searchsorted(_LOOP_CUM[:-1], s, side='right')) - 1
    idx = max(0, min(idx, len(_LOOP_SEGS) - 1))
    frac = (s - _LOOP_CUM[idx]) / _LOOP_SEGS[idx]
    pos = _LOOP_PTS[idx] + frac * _LOOP_DIFFS[idx]
    seg_len = float(_LOOP_SEGS[idx])
    seg_yaw = float(_SEG_YAW[idx])
    blend = min(0.15, 0.5 * seg_len)
    from_start = frac * seg_len
    from_end = seg_len - from_start
    yaw = seg_yaw
    if from_start < blend:
        vertex = float(_VERTEX_YAW[idx])
    elif from_end < blend:
        vertex = float(_VERTEX_YAW[(idx + 1) % len(_VERTEX_YAW)])
    else:
        vertex = None
    if vertex is not None:
        weight = min(from_start, from_end) / blend
        yaw = vertex + weight * math.atan2(math.sin(seg_yaw - vertex), math.cos(seg_yaw - vertex))
        yaw = math.atan2(math.sin(yaw), math.cos(yaw))
    return float(pos[0]), float(pos[1]), yaw


def raycast_facility(origin, directions, max_range=32.0):
    """Return distance along each ray to the nearest facility surface."""
    n = len(directions)
    best = np.full(n, np.inf, dtype=np.float64)

    # 1. Floor (z = 0) & Ceiling (z = CEILING_Z) planes
    dz = directions[:, 2]
    nz = np.abs(dz) > 1e-9
    plane_z = np.where(dz < 0.0, -origin[2], CEILING_Z - origin[2])
    t_plane = np.full(n, np.inf, dtype=np.float64)
    np.divide(plane_z, dz, out=t_plane, where=nz)
    t_plane[t_plane <= 0.0] = np.inf
    best = np.minimum(best, t_plane)

    # 2. Vectorized float32 AABB slabs for all axis-aligned walls, furniture, racks, lintels
    orig32 = origin.astype(np.float32)
    dir32 = directions.astype(np.float32)
    with np.errstate(divide='ignore', invalid='ignore'):
        inv_dir = np.where(np.abs(dir32) > 1e-7, 1.0 / dir32, np.copysign(1e7, dir32))
        t1 = (_BOX_MIN[None, :, :] - orig32[None, None, :]) * inv_dir[:, None, :]
        t2 = (_BOX_MAX[None, :, :] - orig32[None, None, :]) * inv_dir[:, None, :]
        t_lo = np.max(np.minimum(t1, t2), axis=2)
        t_hi = np.min(np.maximum(t1, t2), axis=2)
        valid_box = (t_hi >= np.maximum(t_lo, 1e-4)) & (t_hi > 0.0)
        t_cand = np.where(t_lo > 0.0, t_lo, t_hi)
        t_cand[~valid_box] = np.inf
        best = np.minimum(best, np.min(t_cand, axis=1).astype(np.float64))

    # 3. Rotated boxes (chamfer wall, ajar/open door leaves, angled partition)
    for rb in FACILITY_ROTATED:
        c, s = math.cos(-rb.yaw), math.sin(-rb.yaw)
        rel = origin[:2] - np.array([rb.cx, rb.cy])
        ox = c * rel[0] - s * rel[1]
        oy = s * rel[0] + c * rel[1]
        dx = c * directions[:, 0] - s * directions[:, 1]
        dy = s * directions[:, 0] + c * directions[:, 1]
        local_dir = np.column_stack((dx, dy, dz))
        local_orig = np.array([ox, oy, origin[2]])
        bmin = np.array([-rb.half_x, -rb.half_y, rb.zmin])
        bmax = np.array([rb.half_x, rb.half_y, rb.zmax])
        with np.errstate(divide='ignore', invalid='ignore'):
            inv = np.where(np.abs(local_dir) > 1e-10, 1.0 / local_dir, np.copysign(1e12, local_dir))
            a = (bmin[None, :] - local_orig[None, :]) * inv
            b = (bmax[None, :] - local_orig[None, :]) * inv
        lo = np.max(np.minimum(a, b), axis=1)
        hi = np.min(np.maximum(a, b), axis=1)
        hit = (hi >= np.maximum(lo, 1e-4)) & (hi > 0.0)
        t_rb = np.where(hit, np.where(lo > 0.0, lo, hi), np.inf)
        best = np.minimum(best, t_rb)

    # 4. Vertical cylinders (pillars, planters, safety bollards)
    dxy = directions[:, :2]
    a_coef = np.sum(dxy * dxy, axis=1)
    nonzero_xy = a_coef > 1e-10
    with np.errstate(invalid='ignore'):
        for cyl in FACILITY_CYLINDERS:
            rel_xy = origin[:2] - np.array([cyl.cx, cyl.cy])
            b_coef = 2.0 * (dxy @ rel_xy)
            c_coef = float(np.dot(rel_xy, rel_xy)) - cyl.radius * cyl.radius
            disc = b_coef * b_coef - 4.0 * a_coef * c_coef
            hit = nonzero_xy & (disc >= 0.0)
            sqrt_disc = np.sqrt(np.where(hit, disc, 0.0))
            t_cand = np.full(n, np.inf, dtype=np.float64)
            np.divide(-b_coef - sqrt_disc, 2.0 * a_coef, out=t_cand, where=hit)
            t_cand = np.where(t_cand > 1e-4, t_cand, np.inf)
            z_hit = origin[2] + t_cand * dz
            valid_z = (z_hit >= cyl.zmin) & (z_hit <= cyl.zmax)
            best = np.minimum(best, np.where(valid_z, t_cand, np.inf))

    # 5. Sloped ADA ramp plane
    with np.errstate(invalid='ignore'):
        for ramp in FACILITY_RAMPS:
            span = (ramp.ymax - ramp.ymin) if ramp.axis == 'y' else (ramp.xmax - ramp.xmin)
            slope = (ramp.z_end - ramp.z_start) / span
            if ramp.axis == 'y':
                denom = dz - slope * directions[:, 1]
                num = ramp.z_start + slope * (origin[1] - ramp.ymin) - origin[2]
            else:
                denom = dz - slope * directions[:, 0]
                num = ramp.z_start + slope * (origin[0] - ramp.xmin) - origin[2]
            valid_r = np.abs(denom) > 1e-9
            t_r = np.full(n, np.inf, dtype=np.float64)
            np.divide(num, denom, out=t_r, where=valid_r)
            t_r = np.where(t_r > 1e-4, t_r, np.inf)
            hx = origin[0] + t_r * directions[:, 0]
            hy = origin[1] + t_r * directions[:, 1]
            inside = (hx >= ramp.xmin) & (hx <= ramp.xmax) & (hy >= ramp.ymin) & (hy <= ramp.ymax)
            best = np.minimum(best, np.where(inside, t_r, np.inf))

    best[best > max_range] = np.inf
    return best
