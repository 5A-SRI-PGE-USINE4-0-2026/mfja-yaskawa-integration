"""Pick and place the Room 315 cube through MoveIt and the PGE ros2_control controllers."""

import argparse
from contextlib import contextmanager
from copy import deepcopy
import json
import math

from builtin_interfaces.msg import Duration
from geometry_msgs.msg import Point, Pose, PoseStamped, Quaternion
from moveit_msgs.msg import (
    AllowedCollisionEntry, AttachedCollisionObject, CollisionObject, Constraints, JointConstraint, MoveItErrorCodes,
    OrientationConstraint, PlanningScene, PlanningSceneComponents, PlanningSceneWorld, PositionIKRequest, RobotState,
)
from moveit_msgs.srv import ApplyPlanningScene, GetCartesianPath, GetPlanningScene, GetPositionIK
import rclpy
from rclpy.signals import SignalHandlerOptions
from ros_gz_interfaces.msg import Contacts
from sensor_msgs.msg import JointState
from shape_msgs.msg import SolidPrimitive
from std_msgs.msg import Header
from tf2_msgs.msg import TFMessage

from moveit_goal import GROUP, JOINTS, MoveItClient, pose_in_world, pose_values
from pick_place.gripper import GripperClient
from pick_place.ros2_control import MAX_TRAJECTORY_POINTS, DirectControl
from pick_place.scene import (
    CUBE, DEFAULT_CONFIG, JAW_JOINTS, JAW_LINKS, SHUTTLE, SHUTTLE_COLLISION,
    SHUTTLE_DECK_SIZE_XY, SHUTTLE_DECK_XY, TABLE, TCP, load_config, shuttle_box,
)

def xyz(pose):
    return pose_values(pose)[:3]


def at_height(pose, height):
    return Pose(
        position=Point(x=pose.position.x, y=pose.position.y, z=pose.position.z + height),
        orientation=pose.orientation,
    )


def relative_pose(pose, frame):
    q = frame.orientation
    inverse_rotation = Quaternion(x=-q.x, y=-q.y, z=-q.z, w=q.w)
    translated = Pose(
        position=Point(x=pose.position.x - frame.position.x,
                       y=pose.position.y - frame.position.y, z=pose.position.z - frame.position.z),
        orientation=pose.orientation,
    )
    return pose_in_world(translated, Pose(orientation=inverse_rotation))


def joint_goal(angles, tolerance=0.001):
    return Constraints(joint_constraints=[
        JointConstraint(joint_name=name, position=angle, tolerance_above=tolerance,
                        tolerance_below=tolerance, weight=1.0)
        for name, angle in zip(JOINTS, angles, strict=True)
    ])


class PickPlace(MoveItClient):
    def __init__(self, node, config, *, shuttle=False):
        super().__init__(node, 'right', joint_states='joint_state_broadcaster/joint_states')
        self.config = config
        self.gripper = GripperClient(node, self.namespace)
        self.control = DirectControl(self)
        self.support = SHUTTLE if shuttle else TABLE
        self.cube = None
        self.cube_stamp = 0.0
        self.jaws = None
        self.contact_time = {}
        self.contact_pairs = {}
        self.grasp = None
        self.scene_attached = False
        self.iteration = 0
        self.shuttle = shuttle
        self.shuttle_pose = None
        self.parked_pose = None
        self.shuttle_moved = False
        self.support_contact_time = -math.inf
        self.opening_lowest_z = None
        self.subscriptions = [
            node.create_subscription(TFMessage, self.path('pick/cube_pose'), self.on_cube, 10),
            node.create_subscription(JointState, self.path('pick/joint_states'), self.on_jaws, 10),
            node.create_subscription(Contacts, self.path('pick/support_contact'), self.on_support, 10),
            *(node.create_subscription(
                Contacts, self.path(f'pick/{side}_contact'),
                lambda message, key=side: self.on_contact(key, message), 10,
            ) for side in ('left', 'right')),
        ]
        if shuttle:
            self.subscriptions.append(
                node.create_subscription(PoseStamped, self.path('pick/shuttle_pose'), self.on_shuttle_pose, 10))

    def on_shuttle_pose(self, message):
        if message.header.frame_id not in ('world', 'room_315_only'):
            return
        self.shuttle_pose = message.pose
        if self.parked_pose is not None:
            linear = math.dist(xyz(message.pose), xyz(self.parked_pose))
            dot = sum(a * b for a, b in zip(pose_values(message.pose)[3:], pose_values(self.parked_pose)[3:]))
            self.shuttle_moved |= linear > 0.003 or abs(dot) < math.cos(0.01 / 2)

    def on_support(self, message):
        for contact in message.contacts:
            parts = [part.name.split('::') for part in (contact.collision1, contact.collision2)]
            if (any(self.support in part and (not self.shuttle or SHUTTLE_COLLISION in part)
                    for part in parts) and any(CUBE in part for part in parts)):
                self.support_contact_time = self.cube_stamp

    def parked(self):
        if self.shuttle and self.shuttle_moved:
            self.log('shuttle_moved')
            raise RuntimeError('The right shuttle must remain parked throughout the deposit.')

    def shuttle_destination(self, tool_orientation):
        self.wait(lambda: self.shuttle_pose is not None and self.shuttle_pose.position.z > 0.5, 20)
        self.parked_pose = self.shuttle_pose
        center, dimensions = shuttle_box()
        deck_x, deck_y = self.config['shuttle']['deck_offset_xy_m']
        edge = self.config['cube']['size_m'] / math.sqrt(2)
        if any(abs(offset) + edge >= span / 2
               for offset, span in zip((deck_x, deck_y), SHUTTLE_DECK_SIZE_XY, strict=True)):
            raise ValueError('The cube target must fit entirely on the shuttle deck.')
        px, py, pz = center
        box = CollisionObject(
            id=SHUTTLE, header=Header(frame_id='world'), operation=CollisionObject.ADD,
            primitives=[SolidPrimitive(type=SolidPrimitive.BOX, dimensions=dimensions)],
            primitive_poses=[pose_in_world(Pose(
                position=Point(x=px, y=py, z=pz), orientation=Quaternion(w=1.0)), self.parked_pose)],
        )
        if not self.call('apply_planning_scene', ApplyPlanningScene, ApplyPlanningScene.Request(
            scene=PlanningScene(is_diff=True, world=PlanningSceneWorld(collision_objects=[box])),
        )).success:
            raise RuntimeError('MoveIt rejected the shuttle collision geometry.')
        target = pose_in_world(Pose(
            position=Point(x=SHUTTLE_DECK_XY[0] + deck_x, y=SHUTTLE_DECK_XY[1] + deck_y,
                           z=pz + (dimensions[2] + self.config['cube']['size_m']) / 2),
            orientation=Quaternion(w=1.0),
        ), self.parked_pose)
        target.orientation = tool_orientation
        self.log('shuttle_parked', shuttle_m=xyz(self.parked_pose), deck_target_m=xyz(target))
        return target

    def on_cube(self, message):
        for transform in message.transforms:
            if transform.child_frame_id == CUBE:
                t = transform.transform.translation
                self.cube = Pose(position=Point(x=t.x, y=t.y, z=t.z),
                                 orientation=transform.transform.rotation)
                if self.opening_lowest_z is not None:
                    self.opening_lowest_z = min(self.opening_lowest_z, t.z)
                stamp = transform.header.stamp
                self.cube_stamp = stamp.sec + stamp.nanosec / 1e9

    def on_jaws(self, message):
        positions = dict(zip(message.name, message.position))
        if all(name in positions and math.isfinite(positions[name]) for name in JAW_JOINTS):
            self.jaws = [positions[name] for name in JAW_JOINTS]

    def on_contact(self, side, message):
        if message.contacts:
            self.contact_pairs[side] = [
                [contact.collision1.name, contact.collision2.name] for contact in message.contacts
            ]
        if any(CUBE in part.name for contact in message.contacts
               for part in (contact.collision1, contact.collision2)):
            self.contact_time[side] = self.cube_stamp

    def contacts(self):
        return {
            side: self.cube_stamp - self.contact_time.get(side, -math.inf) < 0.25
            for side in ('left', 'right')
        }

    def sample_for(self, seconds):
        until = self.cube_stamp + seconds
        self.wait(lambda: self.cube_stamp >= until, 20)

    def log(self, stage, tcp=None, **measurements):
        if self.cube:
            age = self.cube_stamp - self.support_contact_time
            measurements.setdefault('support', self.support)
            measurements.setdefault('support_contact', age <= 0.25)
            measurements.setdefault('support_contact_age_s', age if math.isfinite(age) else None)
        if self.shuttle and self.shuttle_pose:
            measurements.setdefault('shuttle_m', xyz(self.shuttle_pose))
            measurements.setdefault('shuttle_contact', self.cube_stamp - self.support_contact_time <= 0.25)
        print(json.dumps({
            'cycle': self.iteration, 'stage': stage, 'sim_s': self.cube_stamp,
            'jaws_m': self.jaws, 'cube_m': xyz(self.cube) if self.cube else None,
            'cube_quaternion_xyzw': pose_values(self.cube)[3:] if self.cube else None,
            'tcp_m': xyz(tcp) if tcp else None,
            'joint_positions_rad': self.positions,
            'cube_contacts': self.contacts(), **measurements,
        }), flush=True)

    def command(self, action):
        self.gripper.pulse(action, hold=0.25, timeout=5.0)
        self.log('gripper_gpio', request=action,
                 command_topic=self.path('gripper_controller/commands'), gpio_released=self.gripper.states)

    def open(self, action='open'):
        self.command(action)
        self.wait(lambda: min(self.jaws) >= 0.037, 12)

    def tcp(self):
        return self.fk(self.positions, (TCP,))[0]

    def cube_object(self, pose, frame='world'):
        return CollisionObject(
            id=CUBE, header=Header(frame_id=frame), operation=CollisionObject.ADD,
            primitives=[SolidPrimitive(type=SolidPrimitive.BOX,
                                       dimensions=[self.config['cube']['size_m']] * 3)],
            primitive_poses=[pose],
        )

    def sync_scene(self, attached=False):
        remove_attached = AttachedCollisionObject(
            link_name=TCP, object=CollisionObject(id=CUBE, operation=CollisionObject.REMOVE))
        if attached:
            obj = self.cube_object(self.grasp, TCP)
            hand = [AttachedCollisionObject(link_name=TCP, object=obj, touch_links=list(JAW_LINKS))]
            # MoveIt consumes the world object when it attaches the same ID.
            objects = []
        else:
            hand = [remove_attached] if self.scene_attached else []
            objects = [self.cube_object(self.cube)]
        changed = self.call('apply_planning_scene', ApplyPlanningScene, ApplyPlanningScene.Request(
            scene=PlanningScene(
                is_diff=True, robot_state=RobotState(is_diff=True, attached_collision_objects=hand),
                world=PlanningSceneWorld(collision_objects=objects),
            ),
        ))
        if not changed.success:
            raise RuntimeError('MoveIt rejected the cube update.')
        fields = PlanningSceneComponents
        scene = self.call('get_planning_scene', GetPlanningScene, GetPlanningScene.Request(
            components=fields(components=fields.ROBOT_STATE_ATTACHED_OBJECTS | fields.WORLD_OBJECT_NAMES),
        )).scene
        in_world = any(obj.id == CUBE for obj in scene.world.collision_objects)
        in_hand = any(obj.object.id == CUBE for obj in scene.robot_state.attached_collision_objects)
        if (in_hand, in_world) != (attached, not attached):
            raise RuntimeError(f'MoveIt cube state unexpected: attached={in_hand}, world={in_world}.')
        self.scene_attached = attached

    @contextmanager
    def allow_support_touch(self):
        fields = PlanningSceneComponents
        original = self.call('get_planning_scene', GetPlanningScene, GetPlanningScene.Request(
            components=fields(components=fields.ALLOWED_COLLISION_MATRIX),
        )).scene.allowed_collision_matrix
        matrix = deepcopy(original)
        for name in (CUBE, self.support):
            if name not in matrix.entry_names:
                matrix.entry_names.append(name)
                for row in matrix.entry_values:
                    row.enabled.append(False)
                matrix.entry_values.append(AllowedCollisionEntry(enabled=[False] * len(matrix.entry_names)))
        cube, deck = (matrix.entry_names.index(name) for name in (CUBE, self.support))
        matrix.entry_values[cube].enabled[deck] = matrix.entry_values[deck].enabled[cube] = True
        try:
            self.apply_collision_matrix(matrix)
            yield
        finally:
            self.apply_collision_matrix(original)

    def apply_collision_matrix(self, matrix):
        result = self.call('apply_planning_scene', ApplyPlanningScene, ApplyPlanningScene.Request(
            scene=PlanningScene(is_diff=True, allowed_collision_matrix=matrix),
        ))
        if not result.success:
            raise RuntimeError('MoveIt rejected the collision matrix update.')

    def place_on_support(self, target):
        # Compensate the measured offset in the grasp before the final vertical descent.
        actual_tcp = self.tcp()
        offset = pose_in_world(relative_pose(self.cube, actual_tcp), Pose(orientation=target.orientation))
        tool_target = Pose(
            position=Point(x=target.position.x - offset.position.x,
                           y=target.position.y - offset.position.y,
                           z=target.position.z - offset.position.z),
            orientation=target.orientation,
        )
        clearance = 0.006 if self.shuttle else self.config['release_clearance_m']
        self.move('place', at_height(tool_target, clearance), carrying=True)
        with self.allow_support_touch():
            descent_started = self.cube_stamp
            self.move('touchdown', at_height(tool_target, -0.0015), carrying=True, speed=0.025)
            touchdown_tcp = self.tcp()
            if not self.wait_for_support('touchdown', since=descent_started):
                descent_started = self.cube_stamp
                self.move('settle', at_height(tool_target, -0.0025), carrying=True, speed=0.025)
                touchdown_tcp = self.tcp()
                if not self.wait_for_support('settle', since=descent_started):
                    raise RuntimeError('Gazebo did not confirm support. Gripper remains closed.')
            position_error = math.dist(xyz(self.cube), xyz(target))
            height_error = abs(self.cube.position.z - target.position.z)
            if position_error > (0.002 if self.shuttle else 0.012) or height_error > 0.0002:
                self.log('support_off_target', touchdown_tcp, target_cube_m=xyz(target), height_error_m=height_error)
                raise RuntimeError('The supported cube is off target. Gripper remains closed.')
            supported_z = self.cube.position.z
            self.log('supported_before_open', touchdown_tcp)
            self.opening_lowest_z = supported_z
            opening_started = self.cube_stamp
            self.open()
            self.sample_for(0.40)
            if not self.wait_for_support('after_open', since=opening_started):
                raise RuntimeError('Gazebo did not confirm support after opening.')
            downward_motion = supported_z - self.opening_lowest_z
            self.opening_lowest_z = None
            if max(downward_motion, abs(self.cube.position.z - supported_z)) > 0.0015:
                raise RuntimeError('The cube shifted vertically after opening on the support.')
            self.sync_scene()
        self.log('release', self.tcp(), planner_payload=False,
                 release_vertical_change_m=self.cube.position.z - supported_z,
                 opening_downward_motion_m=downward_motion)

    def wait_for_support(self, phase, *, since=-math.inf):
        # Resting contact can go quiet after the impact while the fingers still support the cube.
        # Require a contact from this descent and check the measured seating height before release.
        def touching():
            self.parked()
            return (self.support_contact_time >= since
                    and self.cube_stamp - self.support_contact_time <= 0.25)

        try:
            self.wait(touching, 5)
        except TimeoutError:
            self.log('support_unconfirmed', phase=phase)
            return False
        return True

    def move(self, stage, pose, *, seed=None, carrying=False, speed=0.10):
        self.parked()
        if seed is None:
            result = self.call('compute_cartesian_path', GetCartesianPath, GetCartesianPath.Request(
                header=Header(frame_id='world'), start_state=RobotState(is_diff=True),
                group_name=GROUP, link_name=TCP, waypoints=[pose], max_step=0.005,
                revolute_jump_threshold=0.15, avoid_collisions=True,
                max_velocity_scaling_factor=speed, max_acceleration_scaling_factor=speed,
            ))
            if result.error_code.val != MoveItErrorCodes.SUCCESS or result.fraction < 0.9999:
                raise RuntimeError(f'{stage}: Cartesian path fraction {result.fraction:.3f}, '
                                   f'MoveIt code {result.error_code.val}.')
            trajectory = result.solution
        else:
            ik = self.call('compute_ik', GetPositionIK, GetPositionIK.Request(
                ik_request=PositionIKRequest(
                    group_name=GROUP, ik_link_name=TCP, avoid_collisions=True, timeout=Duration(sec=1),
                    pose_stamped=PoseStamped(header=Header(frame_id='world'), pose=pose),
                    robot_state=RobotState(is_diff=True, joint_state=JointState(
                        name=[*JOINTS, *JAW_JOINTS], position=[*seed, *self.jaws],
                    )),
                ),
            ))
            if ik.error_code.val != MoveItErrorCodes.SUCCESS:
                raise RuntimeError(f'{stage}: MoveIt IK failed, code {ik.error_code.val}.')
            state = ik.solution.joint_state
            angles = dict(zip(state.name, state.position))
            path = None
            if self.shuttle and carrying:
                path = Constraints(orientation_constraints=[OrientationConstraint(
                    # tool0 belongs to the MoveIt group and shares the gripper TCP axes.
                    header=Header(frame_id='world'), orientation=pose.orientation, link_name='tool0',
                    absolute_x_axis_tolerance=0.45, absolute_y_axis_tolerance=0.45,
                    absolute_z_axis_tolerance=math.pi,
                    parameterization=OrientationConstraint.ROTATION_VECTOR, weight=1.0,
                )])
            trajectory = self.plan(joint_goal([angles[name] for name in JOINTS], 0.0003),
                                   path_constraints=path).trajectory
        points = trajectory.joint_trajectory.points
        if not 2 <= len(points) <= MAX_TRAJECTORY_POINTS:
            raise RuntimeError(f'{stage}: MoveIt produced {len(points)} points.')
        self.parked()
        request = 'compute_cartesian_path' if seed is None else 'plan_kinematic_path'
        self.control.execute(stage, request, trajectory, check=self.parked)
        self.sample_for(0.15)
        self.parked()
        actual = self.tcp()
        error = math.dist(xyz(actual), xyz(pose))
        if error > 0.009:
            raise RuntimeError(f'{stage}: TCP error {error:.4f} m.')
        measurements = {'target_tcp_m': xyz(pose), 'tcp_error_m': error, 'trajectory_points': len(points)}
        if carrying:
            relative = relative_pose(self.cube, actual)
            slip = math.dist(xyz(self.grasp), xyz(relative))
            dot = sum(a * b for a, b in zip(pose_values(self.grasp)[3:], pose_values(relative)[3:]))
            rotation = 2 * math.acos(min(1.0, abs(dot)))
            if slip > 0.014 or rotation > 0.12 or not all(self.contacts().values()):
                self.log(stage + '_failed', actual, cube_slip_m=slip, cube_rotation_rad=rotation,
                         cube_in_tcp_m=xyz(relative), grasp_in_tcp_m=xyz(self.grasp))
                raise RuntimeError(f'{stage}: cube no longer held, slip {slip:.4f} m, {self.contacts()}.')
            measurements['cube_slip_m'] = slip
            measurements['cube_rotation_rad'] = rotation
        self.log(stage, actual, **measurements)

    def plan(self, constraints, *, path_constraints=None):
        for _ in range(3):
            result = super().plan(constraints, path_constraints=path_constraints)
            count = len(result.trajectory.joint_trajectory.points)
            if 2 <= count <= MAX_TRAJECTORY_POINTS:
                return result
            self.log('replan', rejected_points=count)
        raise RuntimeError(f'MoveIt could not plan within the {MAX_TRAJECTORY_POINTS}-point limit.')

    def rest(self):
        target = self.config['rest_joints_rad']
        plan = self.plan(joint_goal(target))
        self.parked()
        self.control.execute('rest', 'plan_kinematic_path', plan.trajectory, check=self.parked)
        self.sample_for(0.20)
        error = max(abs(actual - goal) for actual, goal in zip(self.positions, target, strict=True))
        if error > 0.01:
            raise RuntimeError(f'Rest error {error:.4f} rad.')
        self.log('rest', self.tcp(), joint_error_rad=error)

    def station(self):
        stations = self.config['stations']
        name = min(stations, key=lambda key: math.dist(stations[key], xyz(self.cube)))
        if math.dist(stations[name], xyz(self.cube)) > 0.016:
            raise RuntimeError(f'The cube is away from the two stations: {xyz(self.cube)}.')
        return name

    def run_cycle(self):
        source = self.station()
        destination = SHUTTLE if self.shuttle else ('B' if source == 'A' else 'A')
        q = Quaternion(**dict(zip(('x', 'y', 'z', 'w'), self.config['grasp_orientation_xyzw'])))
        pick = Pose(position=self.cube.position, orientation=q)
        height = self.config['approach_height_m']
        if self.shuttle:
            place = self.shuttle_destination(q)
            drop = self.config['shuttle']
            transfer_height = drop['approach_height_m']
            transfer_seed = drop['approach_ik_seed_rad']
        else:
            x, y, z = self.config['stations'][destination]
            place = Pose(position=Point(x=x, y=y, z=z), orientation=q)
            transfer_height, transfer_seed = height, None
        start_cube = xyz(self.cube)
        self.sync_scene()
        self.log('start', source=source, destination=destination)
        self.move('approach', at_height(pick, height), seed=self.config['approach_ik_seed_rad'][source])
        self.move('descend', pick)
        self.command('close')
        try:
            self.wait(lambda: all(self.contacts().values()), 8)
        except TimeoutError:
            self.log('grasp_failed', self.tcp(), gazebo_contact_pairs=self.contact_pairs)
            raise RuntimeError('Gazebo did not report cube contact on both fingers.') from None
        self.sample_for(0.25)
        tcp = self.tcp()
        self.grasp = relative_pose(self.cube, tcp)
        if not all(self.contacts().values()) or math.dist(xyz(self.grasp), [0.0] * 3) > 0.014:
            raise RuntimeError(f'The cube is off center or contact is unstable: {xyz(self.grasp)}.')
        self.sync_scene(attached=True)
        self.log('grasp', tcp, planner_payload=True, gazebo_contact_pairs=self.contact_pairs)
        self.move('lift', at_height(pick, height), carrying=True)
        if self.cube.position.z - start_cube[2] < height * 0.70:
            raise RuntimeError('The cube did not lift from the table.')
        self.move('transfer', at_height(place, transfer_height), seed=transfer_seed, carrying=True)
        self.place_on_support(place)
        self.move('retract', at_height(place, transfer_height))
        self.rest()
        self.parked()
        deposit_error = math.dist(xyz(self.cube), xyz(place))
        if deposit_error > (0.002 if self.shuttle else 0.012) or any(self.contacts().values()):
            raise RuntimeError(f'Deposit error {deposit_error:.4f} m.')
        resting_tcp = self.tcp()
        if not self.wait_for_support('after_rest'):
            raise RuntimeError(f'Gazebo did not confirm that the cube remains on {self.support}.')
        self.log('done', resting_tcp, passed=True, deposit_error_m=deposit_error)



def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--config', default=DEFAULT_CONFIG)
    parser.add_argument('--cycles', type=int, default=1)
    parser.add_argument('--gripper-only', action='store_true')
    parser.add_argument('--shuttle', action='store_true', help='Deposit on the parked right Montrac shuttle.')
    args = parser.parse_args()
    if args.cycles < 1:
        parser.error('--cycles must be positive')
    if args.shuttle and (args.cycles != 1 or args.gripper_only):
        parser.error('--shuttle performs a single table-to-shuttle cycle')
    config = load_config(args.config)
    if args.shuttle and 'shuttle' not in config:
        parser.error('--shuttle requires a shuttle section in the configuration')
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node('mfja_pick_place')
    try:
        demo = PickPlace(node, config, shuttle=args.shuttle)
        try:
            demo.wait(lambda: demo.cube is not None and demo.jaws is not None
                      and demo.positions is not None, 75)
        except TimeoutError:
            demo.log('startup_state_incomplete')
            raise
        initial_cube = xyz(demo.cube)
        demo.sample_for(0.30)
        if math.dist(initial_cube, xyz(demo.cube)) > 0.005:
            raise RuntimeError('The cube has not settled on the support.')
        demo.station()
        if not demo.gripper.ready(20):
            raise RuntimeError('PGE gripper GPIO commands or state are unavailable.')
        demo.open('init')
        demo.log('initialized')
        if args.gripper_only:
            demo.command('close')
            demo.wait(lambda: max(demo.jaws) <= 0.003, 12)
            demo.log('closed')
            demo.open()
            demo.log('opened', passed=True)
        else:
            with demo.control.point_queue() as controller:
                demo.log('point_queue_started', **controller)
                for demo.iteration in range(1, args.cycles + 1):
                    demo.run_cycle()
            demo.log('point_queue_stopped')
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
