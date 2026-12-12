"""Allowlisted projection of incoming rosbridge messages to browser telemetry."""

import json


TOPICS = {
    '/map': ('map', 'nav_msgs/msg/OccupancyGrid', 750),
    '/raphael/ui/map': ('audit_map', 'nav_msgs/msg/OccupancyGrid', 750),
    '/raphael/ui/pose': ('pose', 'geometry_msgs/msg/PoseStamped', 100),
    '/raphael/ui/dynamic_boxes': ('obstacles', 'visualization_msgs/msg/MarkerArray', 200),
    '/raphael/ui/cloud_preview': ('cloud', 'sensor_msgs/msg/PointCloud', 500),
    '/raphael/fleet/diagnostics': ('health', 'diagnostic_msgs/msg/DiagnosticArray', 300),
    '/raphael/ui/findings': ('finding', 'std_msgs/msg/String', 0),
}


def subscription_requests():
    for topic, (_, type_name, throttle_ms) in TOPICS.items():
        yield {
            'op': 'subscribe', 'topic': topic, 'type': type_name,
            'throttle_rate': throttle_ms, 'queue_length': 1 if throttle_ms else 128,
        }


def project(raw):
    if not isinstance(raw, dict) or raw.get('op') != 'publish':
        return None
    topic, message = raw.get('topic'), raw.get('msg')
    if not isinstance(topic, str) or topic not in TOPICS or not isinstance(message, dict):
        return None
    key = TOPICS[topic][0]
    if key in ('map', 'audit_map'):
        info = message.get('info')
        if not isinstance(info, dict):
            return None
        width, height = info.get('width'), info.get('height')
        data = message.get('data')
        if (type(width) is not int or type(height) is not int
                or not 1 <= width <= 2048 or not 1 <= height <= 2048
                or not isinstance(data, list) or len(data) != width * height
                or len(data) > 1024 * 1024):
            return None
    elif key in ('cloud', 'obstacles'):
        name, limit = ('points', 5000) if key == 'cloud' else ('markers', 256)
        if not isinstance(message.get(name), list) or len(message[name]) > limit:
            return None
    elif key == 'finding':
        payload = message.get('data')
        if not isinstance(payload, str) or len(payload) > 8192:
            return None
        try:
            finding = json.loads(payload)
        except ValueError:
            return None
        if not isinstance(finding, dict) or not isinstance(finding.get('finding_id'), str):
            return None
        if finding.get('status') not in ('pass', 'fail', 'review', 'unknown', 'not_applicable'):
            return None
        message = finding
    return key, message
