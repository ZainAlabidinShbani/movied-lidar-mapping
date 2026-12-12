"""Validate the selected sensor mount profile before publishing static TF."""

import math
import re

import yaml


def validate_extrinsics(path, profile, base_frame):
    with path.open(encoding='utf-8') as stream:
        profiles = yaml.safe_load(stream)
    if not isinstance(profiles, dict) or not isinstance(profiles.get(profile), dict):
        raise ValueError(f'{path}: expected an extrinsics mapping for {profile}')
    mounts = profiles[profile]
    frames = {base_frame}
    for name in ('front', 'rear', 'camera', 'imu'):
        mount = mounts.get(name, {})
        if not isinstance(mount, dict):
            raise ValueError(f'{path}: {profile}.{name} must be a mapping')
        frame, xyz, rpy = (mount.get(key) for key in ('frame', 'xyz', 'rpy'))
        if name in ('camera', 'imu') and all(value is None for value in (frame, xyz, rpy)):
            continue
        if (not isinstance(frame, str) or not re.fullmatch(r'[A-Za-z0-9_][A-Za-z0-9_/-]*', frame)
                or frame in frames):
            raise ValueError(f'{path}: {profile}.{name}.frame must be a unique sensor frame ID')
        for key, values in (('xyz', xyz), ('rpy', rpy)):
            if (not isinstance(values, list) or len(values) != 3 or
                    any(type(value) not in (int, float) or not math.isfinite(value)
                        for value in values)):
                raise ValueError(f'{path}: {profile}.{name}.{key} must contain three finite numbers')
        frames.add(frame)


FRAME_ID = re.compile(r'[A-Za-z0-9_][A-Za-z0-9_/-]*')


def wrap_angle(angle):
    """Wrap to (-pi, pi]."""
    wrapped = math.remainder(angle, 2.0 * math.pi)
    return math.pi if wrapped == -math.pi else wrapped


def load_live_mount(path, base_frame=None):
    """Return (parent, frame, xyz, rpy) of the live profile's single LiDAR mount.

    upside_down: true adds pi to roll. base_frame, when given, overrides parent.
    """
    with path.open(encoding='utf-8') as stream:
        profiles = yaml.safe_load(stream)
    mount = (profiles or {}).get('live', {}).get('lidar') if isinstance(profiles, dict) else None
    if not isinstance(mount, dict):
        raise ValueError(f'{path}: expected a live.lidar mapping')
    unknown = set(mount) - {'parent', 'frame', 'xyz', 'rpy', 'upside_down'}
    if unknown:
        raise ValueError(f'{path}: live.lidar has unknown keys {sorted(unknown)} '
                         '(the live profile holds one shared LiDAR frame only)')
    parent = base_frame or mount.get('parent')
    frame = mount.get('frame')
    for key, value in (('parent', parent), ('frame', frame)):
        if not isinstance(value, str) or not FRAME_ID.fullmatch(value):
            raise ValueError(f'{path}: live.lidar.{key} must be a frame ID')
    if parent == frame:
        raise ValueError(f'{path}: live.lidar.frame must differ from its parent')
    values = {}
    for key in ('xyz', 'rpy'):
        triple = mount.get(key)
        if (not isinstance(triple, list) or len(triple) != 3 or
                any(type(v) not in (int, float) or not math.isfinite(v) for v in triple)):
            raise ValueError(f'{path}: live.lidar.{key} must contain three finite numbers')
        values[key] = [float(v) for v in triple]
    upside_down = mount.get('upside_down', False)
    if not isinstance(upside_down, bool):
        raise ValueError(f'{path}: live.lidar.upside_down must be true or false')
    roll, pitch, yaw = values['rpy']
    if upside_down:
        roll = wrap_angle(roll + math.pi)
    return parent, frame, values['xyz'], [roll, pitch, yaw]
