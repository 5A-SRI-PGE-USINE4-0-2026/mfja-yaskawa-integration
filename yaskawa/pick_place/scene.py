"""Configuration and Gazebo entities for the optional Room 315 cube demo."""

import math
from pathlib import Path
from xml.etree import ElementTree as ET

from ament_index_python.packages import get_package_share_path
import yaml

DIRECTORY = Path(__file__).resolve().parent
DEFAULT_CONFIG = DIRECTORY / 'room315.yaml'
GRIPPER = DIRECTORY / 'hc10_gripper.xacro'
NAMESPACE = '/yaskawa_RIGHT'
GAZEBO_ROBOT = '/model/yaskawa_RIGHT'
CUBE = 'mfja_pick_cube'
SHUTTLE = 'room315_docked_shuttle'
SHUTTLE_COLLISION = 'room315_shuttle_robot_collision'
# Center and dimensions of the upper face of shuttle.STL in the model frame.
SHUTTLE_DECK_XY = (-0.09349549, 0.0)
SHUTTLE_DECK_SIZE_XY = (0.30, 0.20)
JAW_LINKS = ('gripper_left_jaw', 'gripper_right_jaw')
JAW_JOINTS = tuple(name + '_joint' for name in JAW_LINKS)
TCP = 'gripper_tcp'


def load_config(path):
    with Path(path).open(encoding='utf-8') as stream:
        config = yaml.safe_load(stream)
    cube = config['cube']
    if not 0.035 <= cube['size_m'] <= 0.10 or not 0 < cube['mass_kg'] < 0.5:
        raise ValueError('Cube size or mass is outside the demo gripper range.')
    if set(config['stations']) != {'A', 'B'} or cube['start'] not in config['stations']:
        raise ValueError('The demo needs stations A and B and one start station.')
    if set(config['approach_ik_seed_rad']) != set(config['stations']):
        raise ValueError('Provide one approach IK seed per station.')
    vectors = [(pose, 3) for pose in config['stations'].values()]
    vectors.extend((seed, 6) for seed in config['approach_ik_seed_rad'].values())
    vectors.append((cube.setdefault('orientation_rpy_rad', [0.0, 0.0, 0.0]), 3))
    vectors.extend([(config['grasp_orientation_xyzw'], 4), (config['rest_joints_rad'], 6)])
    if any(len(vector) != size or not all(map(math.isfinite, vector)) for vector, size in vectors):
        raise ValueError('Invalid station, orientation, IK seed or rest joint values.')
    if not math.isclose(math.hypot(*config['grasp_orientation_xyzw']), 1.0, abs_tol=1e-6):
        raise ValueError('The grasp orientation must be a unit quaternion.')
    for key in ('spawn_clearance_m', 'approach_height_m', 'release_clearance_m'):
        if not 0 < config[key] < 0.4:
            raise ValueError(f'Invalid {key}.')
    if 'shuttle' in config:
        shuttle = config['shuttle']
        for key, size in (('dock_xyz_yaw', 4), ('deck_offset_xy_m', 2), ('approach_ik_seed_rad', 6)):
            if len(shuttle[key]) != size or not all(map(math.isfinite, shuttle[key])):
                raise ValueError(f'Invalid shuttle {key}.')
        if not 0.01 < shuttle['approach_height_m'] < 0.4:
            raise ValueError('Invalid shuttle approach height.')
    addresses = [config['io'][name] for name in ('init', 'open', 'close')]
    if len(set(addresses)) != 3 or any(
        type(addr) is not int or not 10010 <= addr <= 12567 or addr % 10 > 7 for addr in addresses
    ):
        raise ValueError('Use three distinct and writable MotoROS2 universal output addresses.')
    return config


def docked_shuttle_sdf():
    path = get_package_share_path('mfja_3rd_floor_description') / 'models/room315_shuttle/model.sdf'
    root = ET.parse(path).getroot()
    model = root.find('model')
    model.set('name', SHUTTLE)
    model.find('static').text = 'true'
    model.find('link/kinematic').text = 'false'
    model.find('plugin/publish_link_pose').text = 'false'
    collision = model.find(f".//collision[@name='{SHUTTLE_COLLISION}']")
    # Retain the lower clearance and align the top with the CAD deck at z=0.0785.
    collision.find('pose').text = '-0.078417048 0 -0.00325 0 0 0'
    collision.find('geometry/box/size').text = '0.36 0.22 0.1635'
    return ET.tostring(root, encoding='unicode')


def shuttle_box():
    collision = ET.fromstring(docked_shuttle_sdf()).find(f".//collision[@name='{SHUTTLE_COLLISION}']")
    center = [float(value) for value in collision.findtext('pose').split()[:3]]
    size = [float(value) for value in collision.findtext('geometry/box/size').split()]
    return center, size


def cube_sdf(config, *, shuttle=False):
    size = config['cube']['size_m']
    mass = config['cube']['mass_kg']
    inertia = mass * size**2 / 6
    dimensions = f'{size} {size} {size}'
    contact = f"""
      <sensor name="cube_support" type="contact">
        <always_on>true</always_on>
        <topic>/model/{CUBE}/support_contact</topic>
        <contact>
          <collision>{CUBE}_collision</collision>
          <topic>/model/{CUBE}/support_contact</topic>
        </contact>
      </sensor>""" if shuttle else ''
    return f"""<sdf version="1.9">
  <model name="{CUBE}">
    <link name="cube_link">
      <inertial>
        <mass>{mass}</mass>
        <inertia><ixx>{inertia}</ixx><iyy>{inertia}</iyy><izz>{inertia}</izz></inertia>
      </inertial>
      <collision name="{CUBE}_collision">
        <geometry><box><size>{dimensions}</size></box></geometry>
        <surface>
          <friction><ode><mu>1.4</mu><mu2>1.4</mu2></ode></friction>
          <contact><collide_bitmask>0x0003</collide_bitmask></contact>
        </surface>
      </collision>
      <visual name="cube_visual">
        <geometry><box><size>{dimensions}</size></box></geometry>
        <material><ambient>0.9 0.32 0.03 1</ambient><diffuse>0.94 0.38 0.055 1</diffuse></material>
      </visual>{contact}
    </link>
    <plugin filename="gz-sim-pose-publisher-system" name="gz::sim::systems::PosePublisher">
      <publish_model_pose>true</publish_model_pose>
      <publish_link_pose>false</publish_link_pose>
      <use_pose_vector_msg>true</use_pose_vector_msg>
      <update_frequency>40</update_frequency>
    </plugin>
  </model>
</sdf>"""
