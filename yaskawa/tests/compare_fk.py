#!/usr/bin/env python3
"""Compare the PGE, upstream Yaskawa, and original MFJA kinematic chains."""

import argparse
from pathlib import Path
import json
import math
import re
from xml.etree import ElementTree as ET

import numpy as np

POSES = [
    [0.0] * 6,
    [0.2, -0.4, 0.5, 0.0, 0.3, 0.1],
    [-0.6, 0.4, 0.9, -0.5, -0.4, 0.6],
    [0.8, -0.2, 1.4, 0.55, -0.7, -0.8],
]


def values(text):
    text = re.sub(r'\$\{radians\((-?\d+)\)\}', lambda m: str(math.radians(int(m[1]))), text)
    return [float(value) for value in text.split()]


def rotation(axis, angle):
    x, y, z = axis
    cross = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])
    return np.eye(3) + math.sin(angle) * cross + (1 - math.cos(angle)) * (cross @ cross)


def transform(xyz, matrix):
    result = np.eye(4)
    result[:3, :3] = matrix
    result[:3, 3] = xyz
    return result


def origin(element):
    roll, pitch, yaw = values(element.get('rpy', '0 0 0'))
    return transform(
        values(element.get('xyz', '0 0 0')),
        rotation((0, 0, 1), yaw) @ rotation((0, 1, 0), pitch) @ rotation((1, 0, 0), roll),
    )


def kinematics(path, positions):
    joints = list(ET.parse(path).getroot().iter('joint'))
    frames = {'base_link': np.eye(4)}
    for joint in joints:
        parent = joint.find('parent').get('link').replace('${prefix}', '')
        child = joint.find('child').get('link').replace('${prefix}', '')
        if parent not in frames:
            continue
        pose = frames[parent] @ origin(joint.find('origin'))
        if joint.get('type') == 'revolute':
            index = int(re.search(r'joint_(\d)', joint.get('name'))[1]) - 1
            pose = pose @ transform((0, 0, 0), rotation(values(joint.find('axis').get('xyz')), positions[index]))
        frames[child] = pose
    return frames


def difference(actual, reference):
    rotation_trace = np.trace(actual[:3, :3].T @ reference[:3, :3])
    return {
        'position_m': float(np.linalg.norm(actual[:3, 3] - reference[:3, 3])),
        'orientation_rad': math.acos(float(np.clip((rotation_trace - 1) / 2, -1, 1))),
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('official_dir', type=Path, help='Directory with the two official macro xacros')
    args = parser.parse_args()
    from ament_index_python.packages import get_package_share_path
    pge_urdf = get_package_share_path('mfja_yaskawa_description') / 'urdf'
    local_urdf = get_package_share_path('mfja_3rd_floor_description') / 'urdf'
    for model, macro in [('hc10', 'hc10_macro.xacro'), ('hc10dt', 'hc10dt_b10_macro.xacro')]:
        for pose in POSES:
            pge = kinematics(pge_urdf / macro, pose)
            official = kinematics(args.official_dir / macro, pose)
            local = kinematics(local_urdf / f'yaskawa_{model}.urdf', pose)
            flange = difference(np.linalg.inv(pge['base']) @ pge['flange'],
                                np.linalg.inv(official['base']) @ official['flange'])
            tool = difference(pge['tool0'], official['tool0'])
            native_tool = difference(local['tool0'], official['tool0'])
            assert max(flange['position_m'], tool['position_m']) < 1e-9
            assert max(flange['orientation_rad'], tool['orientation_rad']) < 1e-7
            print(json.dumps({'model': model, 'joints_rad': pose, 'pge_vs_official_flange': flange,
                              'pge_vs_official_tool0': tool, 'native_vs_official_tool0': native_tool}))


if __name__ == '__main__':
    main()
