import math
from pathlib import Path

import pytest
import yaml

from mfja_yaskawa_pick_place.geometry import (
    above, joint_detour, orientation_in_base, point_in_base, quaternion_multiply, rotate,
    tcp_from_tool, to_child, to_parent, tool_from_tcp, yaw_quaternion,
)

CONFIG = Path(__file__).resolve().parents[1] / 'config' / 'table_a_b.yaml'

# Gazebo pick and place of the team repository: room 315 world, arm base pose and stations.
WORLD_BASE = (-15.1622, -3.0, 0.633)
WORLD_YAW = 1.57
WORLD_STATIONS = {'A': (-14.83, -2.79, 0.657374), 'B': (-14.83, -2.90, 0.657374)}
WORLD_GRASP = (1.0, 0.0, 0.0, 0.0)


def close(a, b, tolerance):
    return all(abs(x - y) <= tolerance for x, y in zip(a, b))


def test_rotate_about_z():
    assert close(rotate(yaw_quaternion(math.pi / 2), (1.0, 0.0, 0.0)), (0.0, 1.0, 0.0), 1e-12)


def test_tcp_below_tool_when_tool_points_down():
    down = (1.0, 0.0, 0.0, 0.0)  # half turn about x: tool z axis along -z
    tool = tool_from_tcp((0.3, -0.2, 0.1), down, 0.1182)
    assert close(tool, (0.3, -0.2, 0.2182), 1e-12)
    assert close(tcp_from_tool(tool, down, 0.1182), (0.3, -0.2, 0.1), 1e-12)


def test_above():
    assert above((1.0, 2.0, 3.0), 0.085) == (1.0, 2.0, 3.085)


def test_world_to_base_round_trip():
    point = point_in_base((1.0, 2.0, 3.0), (1.0, 1.0, 1.0), math.pi / 2)
    assert close(point, (1.0, 0.0, 2.0), 1e-12)


def test_frame_change_round_trip():
    # A frame turned a quarter turn about z and shifted, as base_link is in MoveIt's model frame.
    frame = ((0.171, 0.2, 0.613), yaw_quaternion(math.pi / 2))
    position, orientation = to_parent(frame, (1.0, 0.0, 0.0), (1.0, 0.0, 0.0, 0.0))
    assert close(position, (0.171, 1.2, 0.613), 1e-12)
    assert close(orientation, quaternion_multiply(frame[1], (1.0, 0.0, 0.0, 0.0)), 1e-12)
    back = to_child(frame, position, orientation)
    assert close(back[0], (1.0, 0.0, 0.0), 1e-12)
    assert close(back[1], (1.0, 0.0, 0.0, 0.0), 1e-12)


def test_joint_detour():
    direct = [(0.0, 0.0), (0.25, 0.5), (1.0, 2.0)]
    assert joint_detour(direct) < 1e-12
    detour = [(0.0, 0.0), (0.5, 0.0), (1.0, 0.0), (1.0, 1.0)]
    assert abs(joint_detour(detour) - 0.5) < 1e-12


def test_configuration_matches_the_gazebo_pick_and_place():
    """The stations and grasp orientation of the configuration are those of the Gazebo pick and
    place, expressed relative to the arm: the motion of the arm is unchanged."""
    config = yaml.safe_load(CONFIG.read_text(encoding='utf-8'))
    for name, world in WORLD_STATIONS.items():
        expected = point_in_base(world, WORLD_BASE, WORLD_YAW)
        assert close(config['stations'][name], expected, 1e-5), name
    grasp = orientation_in_base(WORLD_GRASP, WORLD_YAW)
    assert close(config['grasp_orientation_xyzw'], grasp, 1e-6)


@pytest.mark.parametrize('q', [(1.0, 0.0, 0.0, 0.0), (0.707388, -0.706825, 0.0, 0.0)])
def test_grasp_orientations_point_the_tool_down(q):
    assert close(rotate(q, (0.0, 0.0, 1.0)), (0.0, 0.0, -1.0), 1e-6)
