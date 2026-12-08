#!/usr/bin/env python3
"""Plan a six-joint target or tool0 pose in MoveIt and execute via MotoROS2."""

import argparse
import json
import math
import time

from action_msgs.msg import GoalStatus
from geometry_msgs.msg import Pose, Quaternion, TransformStamped
from motoros2_interfaces.msg import MotionReadyEnum
from motoros2_interfaces.srv import StartTrajMode
from moveit_msgs.action import ExecuteTrajectory
from moveit_msgs.msg import (
    Constraints, JointConstraint, MoveItErrorCodes, MotionPlanRequest,
    OrientationConstraint, PositionConstraint, RobotState,
)
from moveit_msgs.srv import GetMotionPlan, GetPositionFK
import rclpy
from rclpy.action import ActionClient
from sensor_msgs.msg import JointState
from shape_msgs.msg import SolidPrimitive
from std_msgs.msg import Header
from std_srvs.srv import Trigger
from tf2_geometry_msgs import do_transform_pose

JOINTS = [f'joint_{index}' for index in range(1, 7)]
GROUP = 'DN2P1'


class MoveItClient:
    def __init__(self, node, side, *, joint_states='joint_states'):
        self.node = node
        self.namespace = f'yaskawa_{side.upper()}'
        self.positions = None
        self.sample = 0
        self.subscription = node.create_subscription(
            JointState, self.path(joint_states), self.on_state, 10)

    def path(self, service):
        return f'/{self.namespace}/{service}'

    def on_state(self, message):
        positions = dict(zip(message.name, message.position))
        if all(name in positions and math.isfinite(positions[name]) for name in JOINTS):
            self.positions = [positions[name] for name in JOINTS]
            self.sample += 1

    def wait(self, predicate, seconds):
        end = time.monotonic() + seconds
        while not predicate():
            if time.monotonic() >= end:
                raise TimeoutError(f'{self.namespace}: timeout after {seconds}s')
            rclpy.spin_once(self.node, timeout_sec=0.1)

    def call(self, name, message_type, request):
        client = self.node.create_client(message_type, self.path(name))
        try:
            self.wait(client.service_is_ready, 20)
            future = client.call_async(request)
            self.wait(future.done, 20)
            return future.result()
        finally:
            self.node.destroy_client(client)

    def fk(self, positions, links=('base_link', 'tool0')):
        response = self.call('compute_fk', GetPositionFK, GetPositionFK.Request(
            header=Header(frame_id='world'), fk_link_names=list(links),
            robot_state=RobotState(joint_state=JointState(name=JOINTS, position=positions)),
        ))
        if response.error_code.val != MoveItErrorCodes.SUCCESS:
            raise RuntimeError(f'MoveIt FK failed: {response.error_code}')
        return [item.pose for item in response.pose_stamped]

    def plan(self, constraints, *, path_constraints=None):
        response = self.call('plan_kinematic_path', GetMotionPlan, GetMotionPlan.Request(
            motion_plan_request=MotionPlanRequest(
                group_name=GROUP, start_state=RobotState(is_diff=True),
                goal_constraints=[constraints], allowed_planning_time=8.0, num_planning_attempts=3,
                path_constraints=path_constraints or Constraints(),
                max_velocity_scaling_factor=0.1, max_acceleration_scaling_factor=0.1,
            ),
        )).motion_plan_response
        if response.error_code.val != MoveItErrorCodes.SUCCESS:
            raise RuntimeError(f'MoveIt planning failed: {response.error_code}')
        return response

    def execute(self, trajectory, *, check=None, controller=None):
        action = ActionClient(self.node, ExecuteTrajectory, self.path('execute_trajectory'))
        try:
            self.wait(action.server_is_ready, 20)
            if controller is not None:
                return self.execute_goal(action, trajectory, check, [controller])
            mode = self.call('start_traj_mode', StartTrajMode, StartTrajMode.Request())
            if mode.result_code.value != MotionReadyEnum.READY:
                raise RuntimeError(f'MotoROS2 refused trajectory mode: {mode.message}')
            try:
                return self.execute_goal(action, trajectory, check, [])
            finally:
                result = self.call('stop_traj_mode', Trigger, Trigger.Request())
                if not result.success:
                    self.node.get_logger().error(result.message)
        finally:
            action.destroy()

    def execute_goal(self, action, trajectory, check, controller_names):
        future = action.send_goal_async(ExecuteTrajectory.Goal(
            trajectory=trajectory, controller_names=controller_names))
        self.wait(future.done, 10)
        handle = future.result()
        if not handle.accepted:
            raise RuntimeError('MoveIt rejected the execution goal')
        future = handle.get_result_async()

        def complete():
            if check is not None:
                check()
            return future.done()

        try:
            self.wait(complete, 120)
        except (KeyboardInterrupt, TimeoutError, RuntimeError):
            if rclpy.ok():
                self.wait(handle.cancel_goal_async().done, 10)
            raise
        response = future.result()
        if (response.status != GoalStatus.STATUS_SUCCEEDED
                or response.result.error_code.val != MoveItErrorCodes.SUCCESS):
            raise RuntimeError(f'MoveIt execution failed: {response}')
        return bytes(handle.goal_id.uuid).hex()


def pose_constraint(pose):
    header = Header(frame_id='world')
    position = PositionConstraint(header=header, link_name='tool0', weight=1.0)
    position.constraint_region.primitives = [SolidPrimitive(type=SolidPrimitive.SPHERE, dimensions=[0.003])]
    position.constraint_region.primitive_poses = [pose]
    orientation = OrientationConstraint(
        header=header, link_name='tool0', orientation=pose.orientation, weight=1.0,
        absolute_x_axis_tolerance=0.01, absolute_y_axis_tolerance=0.01,
        absolute_z_axis_tolerance=0.01,
    )
    return Constraints(position_constraints=[position], orientation_constraints=[orientation])


def pose_in_world(pose, base):
    transform = TransformStamped()
    transform.transform.translation.x = base.position.x
    transform.transform.translation.y = base.position.y
    transform.transform.translation.z = base.position.z
    transform.transform.rotation = base.orientation
    return do_transform_pose(pose, transform)


def pose_values(pose):
    return [pose.position.x, pose.position.y, pose.position.z,
            pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('side', choices=['left', 'right'])
    target = parser.add_mutually_exclusive_group(required=True)
    target.add_argument('--joints', nargs=6, type=float, metavar='RAD')
    target.add_argument('--pose', nargs=7, type=float, metavar='XYZ_QXYZW')
    target.add_argument('--demo-pose', action='store_true')
    args = parser.parse_args()
    if not all(map(math.isfinite, args.pose or args.joints or [])):
        parser.error('Le but doit contenir des nombres finis.')
    if args.pose and not math.isclose(math.hypot(*args.pose[3:]), 1.0, abs_tol=1e-6):
        parser.error('Le quaternion doit être unitaire.')

    rclpy.init()
    node = rclpy.create_node('mfja_moveit_goal')
    try:
        client = MoveItClient(node, args.side)
        client.wait(lambda: client.positions is not None, 20)
        initial = list(client.positions)
        pose = None
        if args.joints:
            constraints = Constraints(joint_constraints=[
                JointConstraint(joint_name=name, position=value, tolerance_above=0.001,
                                tolerance_below=0.001, weight=1.0)
                for name, value in zip(JOINTS, args.joints)
            ])
        else:
            if args.demo_pose:
                offsets = [0.08, 0.12, 0.18, 0.04, 0.12, 0.05]
                _, pose = client.fk([value + offset for value, offset in zip(initial, offsets)])
            else:
                pose = Pose()
                pose.position.x, pose.position.y, pose.position.z = args.pose[:3]
                pose.orientation = Quaternion(**dict(zip(('x', 'y', 'z', 'w'), args.pose[3:])))
                base, _ = client.fk(initial)
                pose = pose_in_world(pose, base)
            constraints = pose_constraint(pose)
        plan = client.plan(constraints)
        trajectory = plan.trajectory.joint_trajectory
        target_positions = dict(zip(trajectory.joint_names, trajectory.points[-1].positions))
        started = time.monotonic()
        client.execute(plan.trajectory)
        sample = client.sample
        client.wait(lambda: client.sample > sample, 5)
        actual = list(client.positions)
        joint_error = max(abs(target_positions[name] - value) for name, value in zip(JOINTS, actual))
        measured = {
            'robot': client.namespace, 'group': GROUP, 'points': len(trajectory.points),
            'initial_rad': initial, 'target_rad': [target_positions[name] for name in JOINTS],
            'measured_rad': actual, 'max_joint_error_rad': joint_error,
            'planning_seconds': plan.planning_time, 'execution_wall_seconds': time.monotonic() - started,
        }
        passed = joint_error < 0.01
        if pose is not None:
            _, tool = client.fk(actual)
            actual_pose = pose_values(tool)
            expected_pose = pose_values(pose)
            position_error = math.dist(actual_pose[:3], expected_pose[:3])
            dot = abs(sum(a * b for a, b in zip(actual_pose[3:], expected_pose[3:])))
            angle_error = 2 * math.acos(min(1.0, dot))
            measured.update(pose_world=expected_pose, measured_pose_world=actual_pose,
                            position_error_m=position_error, orientation_error_rad=angle_error)
            passed = passed and position_error < 0.01 and angle_error < 0.03
        print(json.dumps(dict(measured, passed=passed)), flush=True)
        if not passed:
            raise RuntimeError('La cible planifiée ne correspond pas à la position mesurée.')
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
