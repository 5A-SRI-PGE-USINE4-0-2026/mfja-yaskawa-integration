"""Load and check the pick-and-place configuration (config/table_a_b.yaml)."""

import math
from pathlib import Path

import yaml

STATIONS = ('A', 'B')
GRIPPER_REQUESTS = ('init', 'open', 'close')


def default_config_path():
    from ament_index_python.packages import get_package_share_directory
    share = Path(get_package_share_directory('mfja_yaskawa_pick_place'))
    return share / 'config' / 'table_a_b.yaml'


def _vector(value, size, name):
    if (not isinstance(value, (list, tuple)) or len(value) != size
            or not all(isinstance(v, (int, float)) and math.isfinite(v) for v in value)):
        raise ValueError(f'{name}: expected {size} finite numbers, got {value!r}.')
    return [float(v) for v in value]


def _number(value, low, high, name):
    if not isinstance(value, (int, float)) or not low < value < high:
        raise ValueError(f'{name}: expected a number between {low} and {high}, got {value!r}.')
    return float(value)


def _names(value, name):
    if not isinstance(value, list) or not value or not all(isinstance(v, str) and v for v in value):
        raise ValueError(f'{name}: expected a non-empty list of link names.')
    return list(value)


def check_config(config):
    """Return a checked copy of the configuration; raise ValueError on the first error."""
    c = dict(config)
    for key in ('namespace', 'planning_group', 'frame', 'tool_link'):
        if not isinstance(c.get(key), str) or not c[key]:
            raise ValueError(f'{key}: expected a name.')
    c['tcp_offset_m'] = _number(c.get('tcp_offset_m'), 0.0, 0.5, 'tcp_offset_m')

    cube = dict(c.get('cube') or {})
    cube['size_m'] = _number(cube.get('size_m'), 0.01, 0.2, 'cube.size_m')
    if cube.get('start') not in STATIONS:
        raise ValueError(f'cube.start: expected one of {STATIONS}.')
    c['cube'] = cube

    stations = c.get('stations') or {}
    seeds = c.get('approach_ik_seed_rad') or {}
    if set(stations) != set(STATIONS) or set(seeds) != set(STATIONS):
        raise ValueError(f'stations and approach_ik_seed_rad: give exactly {STATIONS}.')
    c['stations'] = {k: _vector(stations[k], 3, f'stations.{k}') for k in STATIONS}
    c['approach_ik_seed_rad'] = {
        k: _vector(seeds[k], 6, f'approach_ik_seed_rad.{k}') for k in STATIONS}
    c['rest_joints_rad'] = _vector(c.get('rest_joints_rad'), 6, 'rest_joints_rad')

    q = _vector(c.get('grasp_orientation_xyzw'), 4, 'grasp_orientation_xyzw')
    norm = math.sqrt(sum(v * v for v in q))
    if abs(norm - 1.0) > 1e-5:
        raise ValueError('grasp_orientation_xyzw: expected a unit quaternion.')
    c['grasp_orientation_xyzw'] = [v / norm for v in q]

    c['approach_height_m'] = _number(c.get('approach_height_m'), 0.0, 0.4, 'approach_height_m')
    c['release_clearance_m'] = _number(
        c.get('release_clearance_m'), 0.0, c['approach_height_m'], 'release_clearance_m')
    c['speed_scaling'] = _number(c.get('speed_scaling'), 0.0, 0.25 + 1e-9, 'speed_scaling')
    c['tcp_tolerance_m'] = _number(c.get('tcp_tolerance_m'), 0.0, 0.05, 'tcp_tolerance_m')
    c['rest_tolerance_rad'] = _number(c.get('rest_tolerance_rad'), 0.0, 0.1, 'rest_tolerance_rad')

    gripper = dict(c.get('gripper') or {})
    if gripper.get('start_request') not in GRIPPER_REQUESTS:
        raise ValueError(f'gripper.start_request: expected one of {GRIPPER_REQUESTS}.')
    for key, high in (('settle_s', 10.0), ('hold_s', 5.0), ('timeout_s', 30.0)):
        gripper[key] = _number(gripper.get(key), 0.0, high, f'gripper.{key}')
    c['gripper'] = gripper

    collision = dict(c.get('collision') or {})
    collision['gripper_links'] = _names(collision.get('gripper_links'), 'collision.gripper_links')
    collision['support_links'] = _names(collision.get('support_links'), 'collision.support_links')
    c['collision'] = collision
    return c


def load_config(path=None):
    path = Path(path) if path else default_config_path()
    with path.open(encoding='utf-8') as stream:
        return check_config(yaml.safe_load(stream))
