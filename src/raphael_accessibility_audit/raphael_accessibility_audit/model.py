"""Inputs and findings shared by the snapshot CLI and the ROS node."""

from dataclasses import dataclass, field
from hashlib import blake2s
from math import cos, isfinite, sin

import numpy as np
import yaml


@dataclass(frozen=True)
class Grid:
    cells: np.ndarray
    resolution: float
    origin: tuple

    def values(self, xy):
        x0, y0, yaw = self.origin
        x, y = (np.atleast_2d(xy) - (x0, y0)).T
        c, s = cos(yaw), sin(yaw)
        col = np.floor((c * x + s * y) / self.resolution).astype(int)
        row = np.floor((-s * x + c * y) / self.resolution).astype(int)
        inside = ((row >= 0) & (row < self.cells.shape[0])
                  & (col >= 0) & (col < self.cells.shape[1]))
        value = np.full(len(row), -1, dtype=np.int16)
        value[inside] = self.cells[row[inside], col[inside]]
        return value


@dataclass(frozen=True)
class Scene:
    cloud: np.ndarray
    route: np.ndarray
    grid: Grid
    frame: str
    revision: int = 0
    stamp_ns: int = 0
    snapshot_path: str | None = None
    observations: tuple = ()


@dataclass(frozen=True)
class Settings:
    interval_m: float = 0.5
    step_interval_m: float = 0.10
    min_step_mm: float = 5.0
    step_error_floor_mm: float = 5.0
    base_height_m: float = 0.0
    surface_kind: str = 'unknown'

    def __post_init__(self):
        if not all(isfinite(value) and value > 0 for value in (
                self.interval_m, self.step_interval_m, self.min_step_mm, self.step_error_floor_mm)):
            raise ValueError('Measurement spacing, step size and error floor must be positive')
        if not isfinite(self.base_height_m) or self.surface_kind not in ('unknown', 'walking', 'ramp'):
            raise ValueError('Invalid base height or surface kind')


@dataclass(frozen=True)
class Measurement:
    category: str
    xyz: np.ndarray
    value: float | None
    unit: str
    uncertainty: float | None = None
    confidence: float | None = None
    reason: str = ''
    details: dict = field(default_factory=dict)


class Standards:
    def __init__(self, path):
        with open(path, encoding='utf-8') as stream:
            config = yaml.safe_load(stream)
        if (not isinstance(config, dict) or not isinstance(config.get('profile'), str)
                or not isinstance(config.get('rules'), dict)):
            raise ValueError('Expected a profile name and rules mapping')
        self.name, self.rules = config['profile'], config['rules']
        for category, rule in self.rules.items():
            if rule is not None and not isinstance(rule, dict):
                raise ValueError(f'{category}: expected a rule mapping or null')
            if rule and 'max_opening_depth_m' in rule and 'deep_opening_min' not in rule:
                raise ValueError(f'{category}: depth-dependent width also requires deep_opening_min')
            for key, value in (rule or {}).items():
                if key in ('min', 'max', 'max_opening_depth_m', 'deep_opening_min', 'possible_bevel_max'):
                    if type(value) not in (int, float) or not isfinite(value):
                        raise ValueError(f'{category}.{key}: expected a finite number')
                if key == 'max_by_surface' and (not isinstance(value, dict) or any(
                        type(limit) not in (int, float) or not isfinite(limit)
                        for limit in value.values())):
                    raise ValueError(f'{category}.{key}: expected finite limits by surface')
                if key == 'leading_edge_m' and (not isinstance(value, list) or len(value) != 2
                        or any(type(bound) not in (int, float) or not isfinite(bound) for bound in value)
                        or value[0] >= value[1]):
                    raise ValueError(f'{category}.{key}: expected increasing finite bounds')

    def evaluate(self, measurement, surface_kind):
        rule = self.rules.get(measurement.category) or {}
        limit = None
        if 'min' in rule:
            limit = {'operator': '>=', 'value': rule['min']}
            if 'max_opening_depth_m' in rule:
                depth = measurement.details.get('opening_depth_m')
                if depth is None and not measurement.reason:
                    return limit, 'review', 'Opening depth is unavailable'
                if depth is not None:
                    boundary = rule['max_opening_depth_m']
                    depth_error = measurement.details.get('opening_depth_uncertainty_m', 0)
                    if depth - depth_error <= boundary < depth + depth_error:
                        return limit, 'review', 'Opening depth uncertainty crosses the rule boundary'
                    if depth > boundary:
                        limit['value'] = rule['deep_opening_min']
        elif 'max' in rule or 'max_by_surface' in rule:
            maximum = rule.get('max', rule.get('max_by_surface', {}).get(surface_kind))
            if maximum is not None:
                limit = {'operator': '<=', 'value': maximum}
        if limit and 'reference' in rule:
            limit['reference'] = rule['reference']
        if limit and 'absolute' in rule:
            limit['absolute'] = rule['absolute']
        if measurement.reason:
            status = 'review' if measurement.category in ('door_width', 'step_rise') else 'unknown'
            return limit, status, measurement.reason
        if measurement.value is None:
            return limit, 'unknown', 'Insufficient geometric support'
        if limit is None:
            return None, 'review', 'No configured limit for this measurement and context'
        uncertainty = measurement.uncertainty
        if uncertainty is None:
            return limit, 'review', 'Measurement uncertainty is unavailable'
        if 'leading_edge_m' in rule:
            edge = measurement.details.get('floor_clearance_m')
            if edge is None:
                return limit, 'review', 'A floor-relative leading edge is unavailable'
            lower, upper = rule['leading_edge_m']
            edge_uncertainty = measurement.details.get('floor_clearance_uncertainty_m', uncertainty)
            if edge + edge_uncertainty <= lower or edge - edge_uncertainty > upper:
                return limit, 'not_applicable', 'Leading edge is outside this rule’s height band'
            if edge - edge_uncertainty <= lower or edge + edge_uncertainty > upper:
                return limit, 'review', 'Leading edge uncertainty crosses the rule’s height band'
        value = measurement.value
        if rule.get('absolute', False):
            value = abs(value)
        low, high, threshold = value - uncertainty, value + uncertainty, limit['value']
        if limit['operator'] == '>=':
            verdict = 'pass' if low >= threshold else 'fail' if high < threshold else 'review'
        else:
            verdict = 'pass' if high <= threshold else 'fail' if low > threshold else 'review'
            if verdict == 'fail' and low <= rule.get('possible_bevel_max', threshold):
                return limit, 'review', 'Check the bevel before evaluating the change in level'
        return limit, verdict, 'Uncertainty overlaps the limit' if verdict == 'review' else ''


def finding(scene, measurement, standards, surface_kind):
    limit, status, reason = standards.evaluate(measurement, surface_kind)
    xyz = [float(value) for value in measurement.xyz]
    location = tuple(round(value / 0.10) for value in xyz)
    token = f'{scene.frame}/{measurement.category}/{location}'.encode()
    return {
        'id': f'{measurement.category}-{blake2s(token, digest_size=6).hexdigest()}',
        'category': measurement.category,
        **dict(zip(('x', 'y', 'z'), xyz)),
        'measured_value': measurement.value,
        'unit': measurement.unit,
        'limit': limit,
        'pass_fail': status,
        'uncertainty': measurement.uncertainty,
        'confidence': measurement.confidence,
        'snapshot_path': scene.snapshot_path,
        'reason': reason,
        'details': measurement.details,
    }
