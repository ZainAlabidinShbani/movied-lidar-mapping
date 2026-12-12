"""Generate auditable measurements from a complete survey scene."""

import numpy as np

from raphael_perception_3d.geometry import ramp_grades

from .features import detect_doors, door_measurement, measure_obstacles, persistent_rise, tread_pair
from .model import Measurement, finding
from .sections import SpatialCloud, floor_z, ground_patch, section_width, stations, wall_planes


def section_inputs(spatial, station, settings):
    points = spatial.query(station.point[:2], 4.0)
    floor, support = ground_patch(points, station, settings.base_height_m)
    level = (floor_z(floor, station.point[:2]) if floor is not None
             else float(station.point[2] - settings.base_height_m))
    walls = wall_planes(points, station, level)
    return points, floor, support, level, walls, section_width(walls, station, level)


def corridor_measurement(scene, station, level, width):
    location = np.r_[station.point[:2], level]
    details = {'station_m': station.distance}
    if width is None:
        return Measurement('corridor_width', location, None, 'm',
                           reason='Opposing walls lack supported cross-sections', details=details)
    length, right, left = width
    cross = np.linspace(right[:2], left[:2], max(5, int(length / scene.grid.resolution)))[1:-1]
    observed = scene.grid.values(cross)
    details['endpoints'] = [right.tolist(), left.tolist()]
    details['observed_cross_section_fraction'] = float(np.mean(observed >= 0))
    reason = ''
    center = scene.grid.values(station.point[:2])[0]
    if center < 0 or details['observed_cross_section_fraction'] < 0.65:
        reason = 'Occupancy grid leaves part of the cross-section unobserved'
    elif center >= 65:
        reason = 'Route center is occupied at this section'
    return Measurement('corridor_width', location, float(length), 'm', 0.025,
                       reason=reason, details=details)


def slope_measurements(station, floor, support, level):
    location = np.r_[station.point[:2], level]
    grades = None if floor is None else ramp_grades(floor, station.tangent)
    for i, category in enumerate(('running_slope', 'cross_slope')):
        if grades is None:
            yield Measurement(category, location, None, '%',
                              reason='A single supported ground plane could not be separated')
            continue
        axis = station.tangent if i == 0 else station.cross
        span = np.ptp(support[:, :2] @ axis)
        residual = np.sqrt(np.mean((support @ floor.normal + floor.offset) ** 2))
        bound = 0.3 + 200 * float(residual) / float(span)
        yield Measurement(category, location, grades[i], '%', bound,
                          details={'plane_support': len(support), 'station_m': station.distance})


def nonoverlapping(candidates, distance, location):
    selected = []
    for candidate in candidates:
        xy = location(candidate)
        if all(np.linalg.norm(xy - location(other)) >= distance for other in selected):
            selected.append(candidate)
    return selected


def door_findings(spatial, route, settings):
    sections = []
    for station in stations(route, min(settings.interval_m, 0.15)):
        points = spatial.query(station.point[:2], 3.8)
        level = float(station.point[2] - settings.base_height_m)
        walls = wall_planes(points, station, level, window=0.20)
        sections.append((station, level, walls, section_width(walls, station, level)))
    candidates = list(detect_doors(sections, spatial))
    # Evaluate all supported jamb slices before choosing a portal location.
    measures = [door_measurement(candidate) for candidate in candidates]
    ordered = sorted(zip(candidates, measures), key=lambda pair: (
        pair[1].value is None, pair[1].details['door_state'] == 'unknown', pair[0][-1]))
    for candidate, measure in nonoverlapping(ordered, 0.65, lambda pair: pair[1].xyz[:2]):
        station = candidate[0]
        # Estimate throat depth from nearby jamb slices with a similar width.
        local = [item[0].distance for item in candidates
                 if abs(item[0].distance - station.distance) <= 0.8
                 and abs(item[-1] - candidate[-1]) <= 0.10]
        measure.details['opening_depth_m'] = max(local) - min(local) + 0.20
        measure.details['opening_depth_uncertainty_m'] = 0.15
        yield measure


def merged_observations(observations):
    grouped = {}
    for stamp, points in observations:
        if stamp > 0 and len(points):
            grouped.setdefault(stamp, []).append(points[np.isfinite(points).all(axis=1)])
    return [(stamp, np.concatenate(parts)) for stamp, parts in sorted(grouped.items())]


def step_findings(spatial, route, observations, settings):
    frames = merged_observations(observations)
    if frames:
        # Search fine returns as well as the coarser display map. Bound the
        # candidate search density independently of the persistence stage.
        count = sum(len(points) for _, points in frames)
        stride = max(1, (count + 119_999) // 120_000)
        fine = SpatialCloud(np.concatenate([points[::stride] for _, points in frames]))
    else:
        fine = spatial
    candidates = []
    for station in stations(route, settings.step_interval_m):
        rise = tread_pair(fine.query(station.point[:2], 0.85), station, settings.base_height_m)
        if rise is None and fine is not spatial:
            rise = tread_pair(spatial.query(station.point[:2], 0.85), station, settings.base_height_m)
        if rise is not None and abs(rise) * 1000 >= settings.min_step_mm:
            candidates.append((station, rise * 1000))
    candidates.sort(key=lambda pair: -abs(pair[1]))
    for station, coarse in nonoverlapping(candidates, 0.45, lambda pair: pair[0].point[:2]):
        location = station.point - np.array([0.0, 0.0, settings.base_height_m])
        result = persistent_rise(station, frames, settings)
        details = {'candidate_rise_mm': coarse, 'station_m': station.distance}
        if result is None:
            yield Measurement('step_rise', location, None, 'mm',
                              reason='Need repeat fine-resolution returns on both treads', details=details)
            continue
        value, bound, count = result
        details.update({
            'supporting_acquisitions': count,
            'interval_mm': [value - bound, value + bound],
            'interval_method': 'bootstrap median across acquisitions with configured error floor',
        })
        yield Measurement('step_rise', location, value, 'mm', bound, 0.95, details=details)


def analyze(scene, standards, settings):
    cloud = np.asarray(scene.cloud, dtype=float)
    if cloud.ndim != 2 or cloud.shape[1] != 3:
        raise ValueError('Expected an XYZ point cloud')
    if (scene.grid.cells.ndim != 2 or scene.grid.resolution <= 0
            or not np.isfinite([scene.grid.resolution, *scene.grid.origin]).all()):
        raise ValueError('Invalid occupancy grid geometry')
    route = np.asarray(scene.route, dtype=float)
    sampled = stations(route, settings.interval_m)
    spatial = SpatialCloud(cloud)
    measurements = []
    regions = []
    for station in sampled:
        points, floor, support, level, _, width = section_inputs(spatial, station, settings)
        measurements.append(corridor_measurement(scene, station, level, width))
        measurements.extend(slope_measurements(station, floor, support, level))
        if floor is not None and scene.grid.values(station.point[:2])[0] >= 0:
            walls = wall_planes(points, station, level, window=1.0, far=True)
            if all(wall is not None for wall in walls):
                regions.append((station, floor, [wall[0] for wall in walls], points))
    if sampled:
        measurements.extend(door_findings(spatial, route, settings))
        measurements.extend(measure_obstacles(regions))
        measurements.extend(step_findings(spatial, route, scene.observations, settings))
    records = {}
    for measurement in measurements:
        record = finding(scene, measurement, standards, settings.surface_kind)
        records.setdefault(record['id'], record)
    findings = list(records.values())
    # Rule review can reflect policy rather than geometric support.
    measured = [item.value for item in measurements if item.category == 'corridor_width'
                and item.value is not None and not item.reason]
    return {
        'schema_version': 1,
        'profile': standards.name,
        'frame_id': scene.frame,
        'map_revision': scene.revision,
        'stamp_ns': scene.stamp_ns,
        'snapshot_path': scene.snapshot_path,
        'route_status': 'sampled' if sampled else 'insufficient_route',
        'station_count': len(sampled),
        'minimum_corridor_width_m': min(measured, default=None),
        'findings': findings,
    }
