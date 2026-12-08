"""Plan with the real MFJA MoveIt configuration against the PGE model."""

from xml.etree import ElementTree as ET

from ament_index_python.packages import get_package_share_path
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from moveit_configs_utils import MoveItConfigsBuilder
import xacro
import yaml

from pick_place.scene import GRIPPER, JAW_LINKS


def arm_srdf(path, robot):
    semantic = ET.parse(path).getroot()
    links = {link.attrib['name'] for link in robot.findall('link')}
    semantic.attrib['name'] = robot.attrib['name']
    for element in list(semantic):
        if element.tag in {'end_effector', 'virtual_joint'} or (
            element.tag == 'group' and element.attrib['name'] == 'hand_group'
        ) or (
            element.tag == 'disable_collisions'
            and not {element.attrib['link1'], element.attrib['link2']} <= links
        ):
            semantic.remove(element)
    return semantic


def set_base_pose(robot, pose):
    origin = robot.find("./joint[@name='base_link_in_world']/origin")
    origin.set('xyz', ' '.join(str(pose[axis]) for axis in ('x', 'y', 'z')))
    origin.set('rpy', f'0 0 {pose["yaw"]}')


def add_room_collisions(robot, semantic, side):
    root = get_package_share_path('mfja_3rd_floor_description')
    environment_models = {
        'table_yaskawa', 'carter_gauche', 'carter_droit',
        'cell_static_gauche_final', 'cell_static_droit_final', 'cell_path_left', 'cell_path_right',
    }
    world = ET.parse(root / 'worlds/room_315_only.world')
    arm_table = 'room315_yaskawa_table_1' if side == 'left' else 'room315_yaskawa_table_2'
    for item in world.findall('./world/include'):
        model = item.findtext('uri').removeprefix('model://')
        if model not in environment_models:
            continue
        name = item.findtext('name')
        pose = item.findtext('pose').split()
        sdf = ET.parse(root / 'models' / model / 'model.sdf')
        mesh = sdf.find('.//collision/geometry/mesh')
        if mesh is None:
            continue
        mesh_path = root / 'models' / mesh.findtext('uri').removeprefix('model://')
        link = ET.SubElement(robot, 'link', name=name)
        geometry = ET.SubElement(ET.SubElement(link, 'collision'), 'geometry')
        ET.SubElement(geometry, 'mesh', filename=mesh_path.as_uri(), scale=mesh.findtext('scale', '1 1 1'))
        joint = ET.SubElement(robot, 'joint', name=f'{name}_in_world', type='fixed')
        ET.SubElement(joint, 'parent', link='world')
        ET.SubElement(joint, 'child', link=name)
        ET.SubElement(joint, 'origin', xyz=' '.join(pose[:3]), rpy=' '.join(pose[3:]))
        if name == arm_table:
            ET.SubElement(semantic, 'disable_collisions', link1=name, link2='base_link', reason='Adjacent')


def launch_setup(context):
    side = LaunchConfiguration('side').perform(context)
    scene = LaunchConfiguration('scene').perform(context)
    pick_place = LaunchConfiguration('pick_place').perform(context) == 'true'
    if pick_place and (side != 'right' or scene != 'room_315'):
        raise RuntimeError('The pick-and-place scene uses the right HC10 in room_315.')
    real = get_package_share_path('motoman_hc10_moveit_config') / 'config'
    description = get_package_share_path('mfja_yaskawa_description')
    cell_path = get_package_share_path('mfja_yaskawa_gazebo') / 'config/yaskawa_cell.yaml'
    with cell_path.open(encoding='utf-8') as stream:
        arm = yaml.safe_load(stream)['robots'][side]
    namespace = arm['namespace']
    urdf_path = description / 'robots' / f'{arm["model"]}_robot.urdf.xacro'
    mappings = {'gripper_description_file': str(GRIPPER)} if pick_place else {}
    robot = ET.fromstring(xacro.process_file(str(urdf_path), mappings=mappings).toxml())
    semantic = arm_srdf(real / f'{namespace}.srdf', robot)
    if pick_place:
        for link1, link2 in [('link_6', 'gripper'), *(('gripper', jaw) for jaw in JAW_LINKS)]:
            ET.SubElement(semantic, 'disable_collisions', link1=link1, link2=link2, reason='Adjacent')
    if scene == 'room_315':
        set_base_pose(robot, arm['room_315_pose'])
        add_room_collisions(robot, semantic, side)
    elif scene == 'empty':
        set_base_pose(robot, arm['standalone_pose'])

    controller_config = real / 'moveit_controllers.yaml'
    if pick_place:
        controller_config = get_package_share_path('mfja_yaskawa_bringup') / 'config/moveit_controllers.yaml'
    config = (
        MoveItConfigsBuilder(namespace, package_name='motoman_hc10_moveit_config')
        .robot_description(file_path=urdf_path)
        .robot_description_semantic(file_path=real / f'{namespace}.srdf')
        .robot_description_kinematics(file_path=real / 'kinematics.yaml')
        .joint_limits(file_path=real / 'joint_limits.yaml')
        .trajectory_execution(file_path=controller_config, moveit_manage_controllers=False)
        .planning_pipelines(pipelines=['ompl'], default_planning_pipeline='ompl')
        .to_moveit_configs()
    ).to_dict()
    if pick_place:
        # Keep retiming and solution validation in the MoveIt pipeline.
        config['ompl']['totg'] = {'resample_dt': 0.18, 'path_tolerance': 0.015}
    config.update({
        'robot_description': ParameterValue(ET.tostring(robot, encoding='unicode'), value_type=str),
        'robot_description_semantic': ParameterValue(
            ET.tostring(semantic, encoding='unicode'), value_type=str),
        'use_sim_time': scene != 'mock',
        'planning_scene_monitor_options': {
            'joint_state_topic': 'pick/joint_states' if pick_place else 'joint_states',
        },
        'publish_robot_description': False,
        'publish_robot_description_semantic': True,
    })
    return [Node(
        package='moveit_ros_move_group',
        executable='move_group',
        namespace=namespace,
        parameters=[config],
        remappings=[
            ('/tf', 'tf'), ('/tf_static', 'tf_static'),
            ('/joint_states', 'pick/joint_states' if pick_place else 'joint_states'),
            *([('joint_states', 'pick/joint_states')] if pick_place else []),
        ],
        output='screen',
    )]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('side', default_value='right', choices=['left', 'right']),
        DeclareLaunchArgument('scene', default_value='room_315', choices=['mock', 'empty', 'room_315']),
        DeclareLaunchArgument('pick_place', default_value='false', choices=['true', 'false']),
        OpaqueFunction(function=launch_setup),
    ])
