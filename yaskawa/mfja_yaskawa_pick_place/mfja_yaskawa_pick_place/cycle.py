"""Pick and place a cube between stations A and B of the right HC10 table.

Every motion is planned with MoveIt (move_group started by yaskawa_moveit.launch.py of
mfja_yaskawa_bringup) and executed by arm_controller; the gripper requests go through
gripper_controller. Nothing here depends on the hardware: the same program runs with mock hardware
(yaskawa_mock.launch.py) and on the real arm (yaskawa_real.launch.py).

Before a run, the operator starts the arm as for any other motion:
    ros2 service call /yaskawa_RIGHT/start_point_queue_mode \
        motoros2_interfaces/srv/StartPointQueueMode {}
    ros2 control switch_controllers -c /yaskawa_RIGHT/controller_manager --activate arm_controller
The program checks that MotoROS2 reports motion possible and that arm_controller and
gripper_controller are active. It never changes the robot's mode itself.

    ros2 run mfja_yaskawa_pick_place pick_place                  # one transfer, cube from A to B
    ros2 run mfja_yaskawa_pick_place pick_place --cycles 2       # A to B, then back to A
    ros2 run mfja_yaskawa_pick_place pick_place --gripper-only   # gripper requests only

Sequence of a transfer (that of the team's Gazebo pick and place): approach above the cube
(inverse kinematics from the station seed, then a planned joint motion), straight descent, close,
straight lift, transfer above the other station, straight descent to the release height, open,
straight retract, planned motion to the rest pose. The transfer is a direct joint motion to the
inverse kinematics solution above the other station (seed of that station), not a straight line:
with the gripper of the planning model, joint 5 changes sign between the two stations, and a
straight line would cross the wrist singularity (joints 4 and 6 aligned). The TCP stays within
5 mm of the straight line and the tool stays vertical. Each motion is checked afterwards against
the measured joint positions. Ctrl+C cancels the motion in progress: arm_controller then holds
the arm where it is.

Frames: the stations are given in base_link. move_group works in the model frame of the planning
model (world) and would need TF to convert any other frame, but the arm's TF is published in its
namespace, where move_group does not listen. So the program asks MoveIt
once for the pose of base_link in the model frame (forward kinematics, no TF involved) and converts
the poses it exchanges with the kinematics services itself.
"""

import argparse
import json
import math
import sys
import time

import rclpy
from action_msgs.msg import GoalStatus
from builtin_interfaces.msg import Duration
from controller_manager_msgs.srv import ListControllers
from geometry_msgs.msg import Point, Pose, PoseStamped, Quaternion
from industrial_msgs.msg import RobotStatus, TriState
from moveit_msgs.action import ExecuteTrajectory
from moveit_msgs.msg import (
    AllowedCollisionEntry, AttachedCollisionObject, CollisionObject, Constraints, JointConstraint,
    MotionPlanRequest, MoveItErrorCodes, PlanningScene, PlanningSceneComponents,
    PlanningSceneWorld, PositionIKRequest, RobotState,
)
from moveit_msgs.srv import (
    ApplyPlanningScene, GetCartesianPath, GetMotionPlan, GetPlanningScene, GetPositionFK,
    GetPositionIK,
)
from rclpy.action import ActionClient
from rclpy.qos import qos_profile_sensor_data
from rclpy.utilities import remove_ros_args
from sensor_msgs.msg import JointState
from shape_msgs.msg import SolidPrimitive
from std_msgs.msg import Header

from mfja_yaskawa_pick_place.config import STATIONS, load_config
from mfja_yaskawa_pick_place.geometry import (
    above, joint_detour, quaternion_conjugate, tcp_from_tool, to_child, to_parent, tool_from_tcp,
)
from mfja_yaskawa_pick_place.gripper import GripperClient

JOINTS = [f'joint_{i}' for i in range(1, 7)]
CUBE = 'pick_place_cube'
IDENTITY = (0.0, 0.0, 0.0, 1.0)
# A planned motion that must be direct may leave the straight line in joint space by this much.
DIRECT_TOLERANCE_RAD = 0.01


def to_pose(position, orientation):
    x, y, z = position
    qx, qy, qz, qw = orientation
    return Pose(position=Point(x=x, y=y, z=z), orientation=Quaternion(x=qx, y=qy, z=qz, w=qw))


class PickPlace:

    def __init__(self, node, config):
        self.node = node
        self.config = config
        self.namespace = config['namespace']
        self.frame = config['frame']
        self.tool = config['tool_link']
        self.group = config['planning_group']
        self.grasp = tuple(config['grasp_orientation_xyzw'])
        self.positions = None
        self.samples = 0
        self.status = None
        self.iteration = 0
        self.model_frame = None
        self.base_in_model = None
        node.create_subscription(
            JointState, self.path('joint_states'), self._on_joints, qos_profile_sensor_data)
        node.create_subscription(
            RobotStatus, self.path('robot_status'), self._on_status, qos_profile_sensor_data)
        self.gripper = GripperClient(node, self.namespace)
        self.execute_client = ActionClient(node, ExecuteTrajectory, self.path('execute_trajectory'))

    # ------------------------------------------------------------------ ROS plumbing
    def path(self, name):
        return f'/{self.namespace}/{name}'

    def _on_joints(self, msg):
        positions = dict(zip(msg.name, msg.position))
        if all(name in positions and math.isfinite(positions[name]) for name in JOINTS):
            self.positions = [positions[name] for name in JOINTS]
            self.samples += 1

    def _on_status(self, msg):
        self.status = msg

    def spin_for(self, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(self.node, timeout_sec=0.05)

    def spin_until(self, predicate, timeout, what):
        end = time.monotonic() + timeout
        while not predicate():
            if time.monotonic() >= end:
                raise TimeoutError(f'{what}: nothing within {timeout:.0f} s.')
            rclpy.spin_once(self.node, timeout_sec=0.05)

    def call(self, name, service_type, request, timeout=20.0):
        client = self.node.create_client(service_type, self.path(name))
        try:
            self.spin_until(client.service_is_ready, timeout, f'service {self.path(name)}')
            future = client.call_async(request)
            self.spin_until(future.done, timeout, f'answer of {self.path(name)}')
            return future.result()
        finally:
            self.node.destroy_client(client)

    def log(self, stage, **values):
        print(json.dumps({'cycle': self.iteration, 'stage': stage,
                          'joint_positions_rad': self.positions, **values}), flush=True)

    # ------------------------------------------------------------------ checks
    def motion_possible(self):
        return self.status is not None and self.status.motion_possible.val == TriState.TRUE

    def check_ready(self, motion=True):
        self.spin_until(lambda: self.positions is not None, 10.0,
                        f'joint states on {self.path("joint_states")} (MotoROS2 or its imitation)')
        if not self.gripper.ready(10.0):
            raise RuntimeError('No gripper state: gripper_controller and joint_state_broadcaster '
                               'must be active.')
        if not motion:
            return
        self.spin_until(lambda: self.status is not None, 10.0,
                        f'robot status on {self.path("robot_status")}')
        if not self.motion_possible():
            raise RuntimeError('MotoROS2 reports that motion is not possible: call '
                               'start_point_queue_mode first (it must answer 1) and check the '
                               'teach pendant.')
        controllers = self.call('controller_manager/list_controllers', ListControllers,
                                ListControllers.Request(), timeout=10.0).controller
        states = {controller.name: controller.state for controller in controllers}
        for name in ('arm_controller', 'gripper_controller'):
            if states.get(name) != 'active':
                raise RuntimeError(f'{name} is {states.get(name, "not loaded")}: activate it '
                                   'first.')
        self.spin_until(self.execute_client.server_is_ready, 20.0,
                        f'MoveIt action {self.path("execute_trajectory")} '
                        '(is yaskawa_moveit.launch.py running?)')

    # ------------------------------------------------------------------ frames
    def forward_kinematics(self, link, positions):
        """Pose of `link` in the model frame, as (frame name, position, orientation)."""
        response = self.call('compute_fk', GetPositionFK, GetPositionFK.Request(
            fk_link_names=[link],
            robot_state=RobotState(joint_state=JointState(name=JOINTS, position=list(positions)))))
        if response.error_code.val != MoveItErrorCodes.SUCCESS or not response.pose_stamped:
            raise RuntimeError(f'MoveIt forward kinematics of {link} failed, '
                               f'code {response.error_code.val}.')
        stamped = response.pose_stamped[0]
        p, q = stamped.pose.position, stamped.pose.orientation
        return stamped.header.frame_id, (p.x, p.y, p.z), (q.x, q.y, q.z, q.w)

    def find_model_frame(self):
        """Read the pose of the base frame in MoveIt's model frame (fixed in the URDF)."""
        name, position, orientation = self.forward_kinematics(self.frame, self.positions)
        if not name:
            raise RuntimeError('MoveIt did not name its model frame.')
        self.model_frame = name
        self.base_in_model = (position, orientation)
        self.log('frames', model_frame=name, base_frame=self.frame,
                 base_in_model_m=list(position), base_in_model_xyzw=list(orientation))

    def in_model(self, position, orientation):
        """Pose given in the base frame, as a message in the model frame."""
        return to_pose(*to_parent(self.base_in_model, position, orientation))

    # ------------------------------------------------------------------ planning scene
    def apply(self, scene, what):
        response = self.call('apply_planning_scene', ApplyPlanningScene,
                             ApplyPlanningScene.Request(scene=scene))
        if not response.success:
            raise RuntimeError(f'MoveIt refused the planning scene update ({what}).')

    def scene(self, components):
        fields = PlanningSceneComponents
        return self.call('get_planning_scene', GetPlanningScene, GetPlanningScene.Request(
            components=fields(components=components))).scene

    def cube_state(self):
        fields = PlanningSceneComponents
        scene = self.scene(fields.ROBOT_STATE_ATTACHED_OBJECTS | fields.WORLD_OBJECT_NAMES)
        in_hand = any(a.object.id == CUBE for a in scene.robot_state.attached_collision_objects)
        in_world = any(o.id == CUBE for o in scene.world.collision_objects)
        return in_hand, in_world

    def cube_box(self):
        size = self.config['cube']['size_m']
        return SolidPrimitive(type=SolidPrimitive.BOX, dimensions=[size, size, size])

    def allow_cube_contacts(self):
        """Let the cube touch the fingers that hold it and the table it rests on."""
        collision = self.config['collision']
        links = collision['gripper_links'] + collision['support_links']
        matrix = self.scene(
            PlanningSceneComponents.ALLOWED_COLLISION_MATRIX).allowed_collision_matrix
        unknown = [link for link in links if link not in matrix.entry_names]
        if unknown:
            self.node.get_logger().warning(
                f'Links not yet in the allowed collision matrix (check their names): {unknown}')
        for name in [CUBE, *links]:
            if name not in matrix.entry_names:
                matrix.entry_names.append(name)
                for row in matrix.entry_values:
                    row.enabled.append(False)
                matrix.entry_values.append(
                    AllowedCollisionEntry(enabled=[False] * len(matrix.entry_names)))
        cube = matrix.entry_names.index(CUBE)
        for link in links:
            index = matrix.entry_names.index(link)
            matrix.entry_values[cube].enabled[index] = True
            matrix.entry_values[index].enabled[cube] = True
        self.apply(PlanningScene(is_diff=True, allowed_collision_matrix=matrix),
                   'allowed contacts of the cube')

    def cube_on_table(self, position):
        in_hand, _ = self.cube_state()
        detach = AttachedCollisionObject(
            link_name=self.tool, object=CollisionObject(id=CUBE, operation=CollisionObject.REMOVE))
        cube = CollisionObject(
            id=CUBE, header=Header(frame_id=self.frame), operation=CollisionObject.ADD,
            primitives=[self.cube_box()], primitive_poses=[to_pose(position, IDENTITY)])
        self.apply(PlanningScene(
            is_diff=True,
            robot_state=RobotState(
                is_diff=True, attached_collision_objects=[detach] if in_hand else []),
            world=PlanningSceneWorld(collision_objects=[cube]),
        ), 'cube on the table')
        if self.cube_state() != (False, True):
            raise RuntimeError('MoveIt: the cube is not on the table in the planning scene.')

    def cube_in_gripper(self):
        # The cube keeps the orientation of the base frame; seen from tool0 it sits at the TCP.
        pose = to_pose((0.0, 0.0, self.config['tcp_offset_m']), quaternion_conjugate(self.grasp))
        cube = CollisionObject(
            id=CUBE, header=Header(frame_id=self.tool), operation=CollisionObject.ADD,
            primitives=[self.cube_box()], primitive_poses=[pose])
        # MoveIt removes the world object of the same id when it attaches this one.
        self.apply(PlanningScene(is_diff=True, robot_state=RobotState(
            is_diff=True, attached_collision_objects=[AttachedCollisionObject(
                link_name=self.tool, object=cube,
                touch_links=self.config['collision']['gripper_links'])],
        )), 'cube in the gripper')
        if self.cube_state() != (True, False):
            raise RuntimeError('MoveIt: the cube is not attached to the gripper.')

    # ------------------------------------------------------------------ motions
    def joint_goal(self, angles, tolerance):
        return Constraints(joint_constraints=[
            JointConstraint(joint_name=name, position=angle, tolerance_above=tolerance,
                            tolerance_below=tolerance, weight=1.0)
            for name, angle in zip(JOINTS, angles)])

    def plan(self, stage, goal):
        speed = self.config['speed_scaling']
        response = self.call('plan_kinematic_path', GetMotionPlan, GetMotionPlan.Request(
            motion_plan_request=MotionPlanRequest(
                group_name=self.group, start_state=RobotState(is_diff=True),
                goal_constraints=[goal], allowed_planning_time=8.0, num_planning_attempts=3,
                max_velocity_scaling_factor=speed, max_acceleration_scaling_factor=speed,
            ))).motion_plan_response
        if response.error_code.val != MoveItErrorCodes.SUCCESS:
            raise RuntimeError(f'{stage}: MoveIt planning failed, code {response.error_code.val}.')
        return response.trajectory

    def execute(self, stage, trajectory):
        points = len(trajectory.joint_trajectory.points)
        if points == 0:
            raise RuntimeError(f'{stage}: MoveIt returned an empty trajectory.')
        if points == 1:
            # The arm is already at the target (for instance after an interrupted run): nothing to
            # execute. The check that follows each motion still compares the measured position.
            return 0
        if not self.motion_possible():
            raise RuntimeError(f'{stage}: MotoROS2 reports that motion is not possible.')
        future = self.execute_client.send_goal_async(ExecuteTrajectory.Goal(trajectory=trajectory))
        self.spin_until(future.done, 10.0, f'{stage}: acceptance of the motion by MoveIt')
        handle = future.result()
        if not handle.accepted:
            raise RuntimeError(f'{stage}: MoveIt refused to execute the motion.')
        result = handle.get_result_async()
        try:
            self.spin_until(result.done, 300.0, f'{stage}: end of the motion')
        except BaseException:
            # Ctrl+C or timeout: cancel the motion, as move_joint.py does.
            print(f'\n{stage}: cancelling the motion...', file=sys.stderr, flush=True)
            cancel = handle.cancel_goal_async()
            rclpy.spin_until_future_complete(self.node, cancel, timeout_sec=2.0)
            raise
        response = result.result()
        if (response.status != GoalStatus.STATUS_SUCCEEDED
                or response.result.error_code.val != MoveItErrorCodes.SUCCESS):
            raise RuntimeError(f'{stage}: the motion failed (status {response.status}, '
                               f'MoveIt code {response.result.error_code.val}).')
        return points

    def wait_new_state(self, stage):
        self.spin_for(0.2)
        sample = self.samples
        self.spin_until(lambda: self.samples > sample, 5.0,
                        f'{stage}: joint states after the motion')

    def tcp(self, positions):
        """TCP position in the base frame for the given joint positions."""
        name, position, orientation = self.forward_kinematics(self.tool, positions)
        if name != self.model_frame:
            raise RuntimeError(f'MoveIt answered in frame {name}, not {self.model_frame}.')
        position, orientation = to_child(self.base_in_model, position, orientation)
        return tcp_from_tool(position, orientation, self.config['tcp_offset_m'])

    def move(self, stage, tcp_target, seed=None, direct=False):
        """Bring the TCP to `tcp_target` with the grasp orientation: a straight line, or with a
        seed a planned joint motion to the inverse kinematics solution. With `direct`, the
        planned motion must be a straight line in joint space."""
        speed = self.config['speed_scaling']
        tool_position = tool_from_tcp(tcp_target, self.grasp, self.config['tcp_offset_m'])
        tool = self.in_model(tool_position, self.grasp)
        if seed is None:
            result = self.call('compute_cartesian_path', GetCartesianPath, GetCartesianPath.Request(
                header=Header(frame_id=self.model_frame), start_state=RobotState(is_diff=True),
                group_name=self.group, link_name=self.tool, waypoints=[tool], max_step=0.005,
                revolute_jump_threshold=0.15, avoid_collisions=True,
                max_velocity_scaling_factor=speed, max_acceleration_scaling_factor=speed,
            ))
            if result.error_code.val != MoveItErrorCodes.SUCCESS or result.fraction < 0.9999:
                raise RuntimeError(
                    f'{stage}: straight motion possible on {100 * result.fraction:.1f} % of the '
                    f'way only (MoveIt code {result.error_code.val}).')
            trajectory = result.solution
        else:
            ik = self.call('compute_ik', GetPositionIK, GetPositionIK.Request(
                ik_request=PositionIKRequest(
                    group_name=self.group, ik_link_name=self.tool, avoid_collisions=True,
                    timeout=Duration(sec=1),
                    pose_stamped=PoseStamped(header=Header(frame_id=self.model_frame), pose=tool),
                    robot_state=RobotState(is_diff=True, joint_state=JointState(
                        name=JOINTS, position=list(seed))),
                )))
            if ik.error_code.val != MoveItErrorCodes.SUCCESS:
                raise RuntimeError(f'{stage}: no inverse kinematics solution '
                                   f'(MoveIt code {ik.error_code.val}).')
            solution = dict(zip(ik.solution.joint_state.name, ik.solution.joint_state.position))
            trajectory = self.plan(stage, self.joint_goal([solution[n] for n in JOINTS], 0.0003))
            if direct:
                detour = joint_detour([p.positions for p in trajectory.joint_trajectory.points])
                if detour > DIRECT_TOLERANCE_RAD:
                    raise RuntimeError(f'{stage}: MoveIt planned a detour ({detour:.3f} rad from '
                                       'the direct joint motion); nothing was executed.')
        points = self.execute(stage, trajectory)
        self.wait_new_state(stage)
        actual = self.tcp(self.positions)
        error = math.dist(actual, tcp_target)
        self.log(stage, target_tcp_m=list(tcp_target), tcp_m=list(actual), tcp_error_m=error,
                 trajectory_points=points)
        if error > self.config['tcp_tolerance_m']:
            raise RuntimeError(f'{stage}: the TCP is {1000 * error:.1f} mm from its target '
                               '(did the arm follow?).')

    def rest(self):
        target = self.config['rest_joints_rad']
        points = self.execute('rest', self.plan('rest', self.joint_goal(target, 0.001)))
        self.wait_new_state('rest')
        error = max(abs(actual - goal) for actual, goal in zip(self.positions, target))
        self.log('rest', joint_error_rad=error, trajectory_points=points)
        if error > self.config['rest_tolerance_rad']:
            raise RuntimeError(f'rest: joint error {error:.4f} rad (did the arm follow?).')

    def gripper_request(self, request, stage):
        settings = self.config['gripper']
        self.gripper.pulse(request, settings['hold_s'], settings['timeout_s'])
        self.spin_for(settings['settle_s'])
        self.log(stage, gripper_request=request)

    # ------------------------------------------------------------------ cycle
    def transfer(self, source):
        """Move the cube from station `source` to the other one; return the new station."""
        destination = 'B' if source == 'A' else 'A'
        stations = self.config['stations']
        height = self.config['approach_height_m']
        pick, place = stations[source], stations[destination]
        self.cube_on_table(pick)
        self.log('start', source=source, destination=destination)
        self.move('approach', above(pick, height), seed=self.config['approach_ik_seed_rad'][source])
        self.move('descend', pick)
        self.gripper_request('close', 'grasp')
        self.cube_in_gripper()
        self.move('lift', above(pick, height))
        self.move('transfer', above(place, height),
                  seed=self.config['approach_ik_seed_rad'][destination], direct=True)
        self.move('place', above(place, self.config['release_clearance_m']))
        self.gripper_request('open', 'release')
        self.cube_on_table(place)
        self.move('retract', above(place, height))
        self.rest()
        self.log('done', source=source, destination=destination)
        return destination


def main():
    parser = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    parser.add_argument('--config', help='configuration file (default: config/table_a_b.yaml '
                                         'of this package)')
    parser.add_argument('--cycles', type=int, default=1,
                        help='number of transfers, alternately A to B and B to A (default 1)')
    parser.add_argument('--start', choices=STATIONS,
                        help='station of the cube at the start (default: cube.start)')
    parser.add_argument('--gripper-only', action='store_true',
                        help='only the gripper requests: start request, close, open')
    args = parser.parse_args(remove_ros_args(sys.argv)[1:])
    if args.cycles < 1:
        parser.error('--cycles must be at least 1')
    try:
        config = load_config(args.config)
    except (OSError, ValueError) as error:
        parser.error(f'configuration: {error}')

    rclpy.init()
    node = rclpy.create_node('pick_place')
    cell = PickPlace(node, config)
    try:
        cell.check_ready(motion=not args.gripper_only)
        cell.gripper_request(config['gripper']['start_request'], 'gripper_start')
        if args.gripper_only:
            cell.gripper_request('close', 'closed')
            cell.gripper_request('open', 'opened')
            return 0
        cell.find_model_frame()
        cell.allow_cube_contacts()
        station = args.start or config['cube']['start']
        for cell.iteration in range(1, args.cycles + 1):
            station = cell.transfer(station)
        print(f'Done: the cube is at station {station}.', flush=True)
        return 0
    except KeyboardInterrupt:
        print('Interrupted: the motion in progress was cancelled; arm_controller holds the arm.',
              file=sys.stderr)
        return 130
    except (RuntimeError, TimeoutError, ValueError) as error:
        print(f'Stopped: {error}', file=sys.stderr)
        return 1
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    sys.exit(main())
