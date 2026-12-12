"""Published audit categories and report input helpers."""

import json
from math import isfinite


MODULES = {
    'Corridor width': ('corridor_width',),
    'Door width': ('door_width',),
    'Obstacles and protrusions': ('obstacle_depth', 'protrusion_depth', 'floor_clearance'),
    'Slopes and ramps': ('running_slope', 'cross_slope'),
    'Steps and thresholds': ('step_rise',),
}
CATEGORY_MODULE = {category: module for module, categories in MODULES.items()
                   for category in categories}
STATUSES = ('pass', 'fail', 'review', 'unknown', 'not_applicable')
STATUS_LABEL = {status: status.replace('_', ' ').capitalize() for status in STATUSES}


def number(value):
    if value is None or value == '':
        return None
    try:
        converted = float(value)
    except (TypeError, ValueError):
        return None
    return converted if isfinite(converted) else None


def read_findings(path):
    with path.open(encoding='utf-8') as stream:
        document = json.load(stream)
    if not isinstance(document, dict) or not isinstance(document.get('findings'), list):
        raise ValueError(f'{path}: expected an audit report with a findings list')
    ids = set()
    for row in document['findings']:
        if not isinstance(row, dict):
            raise ValueError(f'{path}: every finding must be an object')
        identifier = row.get('id')
        if not isinstance(identifier, str) or not identifier or identifier in ids:
            raise ValueError(f'{path}: finding IDs must be present and unique')
        if not isinstance(row.get('category'), str) or not row['category']:
            raise ValueError(f'{identifier}: category is required')
        ids.add(identifier)
    return document


def pretty_category(value):
    return str(value).replace('_', ' ').capitalize()
