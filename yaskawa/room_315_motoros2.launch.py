"""Run the original Room 315 and add the PGE Yaskawa models to its world."""

import os
import sys
from pathlib import Path

from ament_index_python.packages import get_package_share_path
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, ExecuteProcess, GroupAction, IncludeLaunchDescription, OpaqueFunction,
    SetEnvironmentVariable,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from pick_place.scene import (
    CUBE, DEFAULT_CONFIG, GAZEBO_ROBOT, GRIPPER, NAMESPACE, SHUTTLE, cube_sdf, docked_shuttle_sdf, load_config,
)


def include(package, filename, **arguments):
    path = get_package_share_path(package) / 'launch' / filename
    return GroupAction([
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(path)), launch_arguments=arguments.items()
        ),
    ])


def launch_arms(context):
    arms = LaunchConfiguration('arms').perform(context)
    partition = LaunchConfiguration('gz_partition').perform(context)
    extra_args = {}
    extra_actions = []
    shuttle = LaunchConfiguration('shuttle_place').perform(context) == 'true'
    if shuttle or LaunchConfiguration('pick_place').perform(context) == 'true':
        if 'right' not in arms.split(','):
            raise RuntimeError('Le pick-and-place nécessite le HC10 droit.')
        config = load_config(LaunchConfiguration('pick_config').perform(context))
        if shuttle and 'shuttle' not in config:
            raise ValueError('Le mode navette nécessite une section shuttle dans pick_config.')
        extra_args['right_gripper_description_file'] = str(GRIPPER)
        extra_args['right_gripper_io_addresses'] = ','.join(
            str(config['io'][action]) for action in ('init', 'open', 'close')
        )
        x, y, z = config['stations'][config['cube']['start']]
        roll, pitch, yaw = config['cube']['orientation_rpy_rad']
        topics = [
            (f'{GAZEBO_ROBOT}/gripper/command', 'std_msgs/msg/Float64]gz.msgs.Double', 'gripper_command'),
            (f'/world/room_315_only{GAZEBO_ROBOT}/joint_state', 'sensor_msgs/msg/JointState[gz.msgs.Model',
             'joint_states'),
            (f'/model/{CUBE}/pose', 'tf2_msgs/msg/TFMessage[gz.msgs.Pose_V', 'cube_pose'),
            *((f'{GAZEBO_ROBOT}/gripper/{side}_contact', 'ros_gz_interfaces/msg/Contacts[gz.msgs.Contacts',
               f'{side}_contact') for side in ('left', 'right')),
            (f'/model/{CUBE}/support_contact', 'ros_gz_interfaces/msg/Contacts[gz.msgs.Contacts',
             'support_contact'),
        ]
        if shuttle:
            topics.append(
                (f'/model/{SHUTTLE}/pose', 'geometry_msgs/msg/PoseStamped[gz.msgs.Pose', 'shuttle_pose'))
        extra_actions = [
            SetEnvironmentVariable('GZ_PARTITION', partition),
            ExecuteProcess(
                cmd=[sys.executable, '-m', 'pick_place.gazebo_gripper', NAMESPACE],
                name='mfja_gazebo_gripper', output='screen',
            ),
            Node(
                package='ros_gz_sim', executable='create', name='spawn_pick_cube', output='screen',
                arguments=['-world', 'room_315_only', '-name', CUBE, '-string', cube_sdf(config),
                           '-x', str(x), '-y', str(y), '-z', str(z + config['spawn_clearance_m']),
                           '-R', str(roll), '-P', str(pitch), '-Y', str(yaw)],
            ),
            Node(
                package='ros_gz_bridge', executable='parameter_bridge', name='mfja_pick_bridge', output='screen',
                arguments=[topic + '@' + types for topic, types, _ in topics],
                remappings=[(topic, f'{NAMESPACE}/pick/{name}') for topic, _, name in topics],
            ),
            GroupAction([IncludeLaunchDescription(
                PythonLaunchDescriptionSource(str(Path(__file__).with_name('moveit_motoros2.launch.py'))),
                launch_arguments={'side': 'right', 'scene': 'room_315', 'pick_place': 'true'}.items(),
            )]),
        ]
        if shuttle:
            sx, sy, sz, syaw = config['shuttle']['dock_xyz_yaw']
            extra_actions.append(Node(
                package='ros_gz_sim', executable='create', name='spawn_docked_shuttle', output='screen',
                arguments=['-world', 'room_315_only', '-name', SHUTTLE, '-string', docked_shuttle_sdf(),
                           '-x', str(sx), '-y', str(sy), '-z', str(sz), '-Y', str(syaw)],
            ))
    return [
        include(
            'mfja_yaskawa_gazebo', 'yaskawa_gazebo.launch.py',
            robots=arms, start_gazebo='false', world_name='room_315_only',
            poses='room_315', gz_partition=partition, **extra_args,
        ),
        *extra_actions,
    ]


def launch_room(context):
    moving = LaunchConfiguration('shuttles_moving')
    shuttle = LaunchConfiguration('shuttle_place').perform(context) == 'true'
    if shuttle:
        moving = 'false'
    return [
        include(
            'mfja_3rd_floor_bringup', 'room_315_only.launch.py',
            robots='kuka1,staubli1', world_name='room_315_only',
            gui=LaunchConfiguration('gui'), start_paused='false',
            gz_partition=LaunchConfiguration('gz_partition'),
            enable_room315_kinematic_shuttles='true',
            room315_right_shuttle_count='0' if shuttle else '1', room315_left_shuttle_count='1',
            room315_shuttles_start_enabled=moving,
        ),
        OpaqueFunction(function=launch_arms),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('arms', default_value='left,right', choices=['left', 'right', 'left,right']),
        DeclareLaunchArgument('gui', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('shuttles_moving', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('gz_partition', default_value=os.environ['GZ_PARTITION']),
        DeclareLaunchArgument('pick_place', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('shuttle_place', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('pick_config', default_value=str(DEFAULT_CONFIG)),
        OpaqueFunction(function=launch_room),
    ])
