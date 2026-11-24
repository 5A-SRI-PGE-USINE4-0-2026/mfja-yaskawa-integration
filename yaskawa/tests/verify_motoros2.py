#!/usr/bin/env python3
"""Exercise the public action and services, then compare ROS and Gazebo states."""

import argparse
from copy import deepcopy
import json
import math
import subprocess
import time

from action_msgs.msg import GoalStatus
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from industrial_msgs.msg import RobotStatus
from motoros2_interfaces.msg import MotionReadyEnum
from motoros2_interfaces.srv import ReadSingleIO, ResetError, StartTrajMode, WriteSingleIO
import rclpy
from rclpy.action import ActionClient, get_action_server_names_and_types_by_node
from sensor_msgs.msg import JointState
from std_srvs.srv import Trigger
from trajectory_msgs.msg import JointTrajectoryPoint

JOINTS = [f'joint_{index}' for index in range(1, 7)]
TOLERANCE = 0.01


def report(test, **measurements):
    print(json.dumps({'test': test, 'passed': True, **measurements}), flush=True)


def errors(actual, expected):
    return [abs(a - b) for a, b in zip(actual, expected, strict=True)]


class Arm:
    def __init__(self, node, side):
        self.node = node
        self.namespace = f'yaskawa_{side.upper()}'
        self.position = self.status = None
        self.samples = 0
        self.stamp = 0.0
        self.action = ActionClient(node, FollowJointTrajectory, self.path('follow_joint_trajectory'))
        self.subscriptions = [
            node.create_subscription(JointState, self.path('joint_states'), self.on_state, 10),
            node.create_subscription(RobotStatus, self.path('robot_status'), self.on_status, 10),
        ]

    def path(self, name):
        return f'/{self.namespace}/{name}'

    def on_state(self, message):
        values = dict(zip(message.name, message.position))
        if all(name in values and math.isfinite(values[name]) for name in JOINTS):
            self.position = [values[name] for name in JOINTS]
            self.stamp = message.header.stamp.sec + message.header.stamp.nanosec / 1e9
            self.samples += 1

    def on_status(self, message):
        self.status = message

    def wait_for(self, predicate, seconds, message):
        deadline = time.monotonic() + seconds
        while not predicate():
            if time.monotonic() >= deadline:
                raise TimeoutError(f'{self.namespace}: {message}')
            rclpy.spin_once(self.node, timeout_sec=0.1)

    def ready(self):
        self.wait_for(
            lambda: self.position is not None and self.status is not None
            and self.action.server_is_ready(),
            90, 'Missing action, joint states, or robot status',
        )
        name = self.path('follow_joint_trajectory')
        servers = [
            (node_name, namespace)
            for node_name, namespace in self.node.get_node_names_and_namespaces()
            if name in dict(get_action_server_names_and_types_by_node(self.node, node_name, namespace))
        ]
        assert servers == [('motoros2_sim', f'/{self.namespace}')], servers

    def result(self, future, seconds=15):
        self.wait_for(future.done, seconds, 'ROS action or service timeout')
        return future.result()

    def service(self, name, service_type, **fields):
        client = self.node.create_client(service_type, self.path(name))
        try:
            self.wait_for(client.service_is_ready, 10, f'Missing service {name}')
            return self.result(client.call_async(service_type.Request(**fields)))
        finally:
            self.node.destroy_client(client)

    def goal(self, target, seconds=2):
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = JOINTS
        goal.trajectory.points = [
            JointTrajectoryPoint(positions=list(self.position), velocities=[0.0] * 6),
            JointTrajectoryPoint(positions=target, velocities=[0.0] * 6,
                                 time_from_start=Duration(sec=seconds)),
        ]
        return goal

    def send(self, goal):
        handle = self.result(self.action.send_goal_async(goal))
        if not handle.accepted:
            raise RuntimeError(f'{self.namespace}: action goal was rejected before execution')
        return handle.get_result_async()

    def reject(self, name, goal, expected_code):
        response = self.result(self.send(goal))
        assert response.status == GoalStatus.STATUS_ABORTED, (name, response)
        assert response.result.error_code == expected_code, (name, response)
        report(name, robot=self.namespace, error_code=response.result.error_code,
               message=response.result.error_string)

    def test_contract(self):
        goal = self.goal(list(self.position))
        assert self.service('stop_traj_mode', Trigger).success
        self.reject('traj_mode_required', goal, -(100000 + MotionReadyEnum.NOT_READY_SERVO_OFF))
        assert self.service('reset_error', ResetError).result_code.value == MotionReadyEnum.READY
        deadline = time.monotonic() + 10
        while True:
            response = self.service('start_traj_mode', StartTrajMode)
            if response.result_code.value == MotionReadyEnum.READY:
                break
            assert response.result_code.value == MotionReadyEnum.NOT_READY_UNSPECIFIED, response
            assert time.monotonic() < deadline, response
            rclpy.spin_once(self.node, timeout_sec=0.1)
        self.wait_for(lambda: self.status.motion_possible.val == 1, 5, 'RobotStatus never ready')
        assert self.service('write_single_io', WriteSingleIO, address=10134, value=1).success
        reply = self.service('read_single_io', ReadSingleIO, address=10134)
        assert reply.success and reply.value == 1, reply
        assert self.service('write_single_io', WriteSingleIO, address=10134, value=0).success
        assert not self.service('write_single_io', WriteSingleIO, address=10138, value=1).success
        report('services_and_status', robot=self.namespace)

        bad_goal = deepcopy(goal)
        bad_goal.trajectory.joint_names[0] = 'joint_1_s'
        self.reject('unknown_joint', bad_goal, -100206)
        bad_goal = deepcopy(goal)
        bad_goal.trajectory.points[1].velocities = []
        self.reject('missing_velocity', bad_goal, -100212)
        bad_goal = deepcopy(goal)
        bad_goal.trajectory.points[1].positions = []
        self.reject('missing_position', bad_goal, -100211)
        bad_goal = deepcopy(goal)
        bad_goal.trajectory.points[1].time_from_start = Duration()
        self.reject('nonincreasing_time', bad_goal, -100210)
        bad_goal = deepcopy(goal)
        bad_goal.trajectory.points[0].positions[0] += 0.1
        self.reject('wrong_start_position', bad_goal, -100204)
        bad_goal = deepcopy(goal)
        bad_goal.trajectory.points[1].positions[2] = 7.0
        self.reject('position_limit', bad_goal, -1)
        bad_goal = deepcopy(goal)
        bad_goal.trajectory.points[1].positions[0] += 0.1
        bad_goal.trajectory.points[1].time_from_start = Duration(nanosec=10_000_000)
        self.reject('segment_speed_limit', bad_goal, -100205)
        bad_goal = deepcopy(goal)
        bad_goal.trajectory.points = [
            JointTrajectoryPoint(positions=list(self.position), velocities=[0.0] * 6,
                                 time_from_start=Duration(sec=index))
            for index in range(201)
        ]
        self.reject('too_many_points', bad_goal, -100202)

    def gazebo_position(self, world):
        topic = f'/world/{world}/model/{self.namespace}/joint_state'
        output = subprocess.check_output(
            ['gz', 'topic', '-e', '-t', topic, '-n', '1', '--json-output'],
            text=True, timeout=10,
        )
        message, _ = json.JSONDecoder().raw_decode(output.lstrip())
        joints = {joint['name']: joint['axis1'].get('position', 0.0)
                  for joint in message['joint'] if joint['name'] in JOINTS}
        return [joints[name] for name in JOINTS]


def verify_motion(arms, world):
    for arm in arms:
        before = list(arm.position)
        gazebo_before = arm.gazebo_position(world) if world else None
        sign = 1 if arm.namespace.endswith('RIGHT') else -1
        delta = [sign * 0.12, 0.06, 0.12, sign * 0.06, 0.08, sign * 0.05]
        target = [position + offset for position, offset in zip(before, delta)]
        initial_stamp = arm.stamp
        initial_samples = arm.samples
        started = time.monotonic()
        response = arm.result(arm.send(arm.goal(target)), seconds=90)
        assert response.status == GoalStatus.STATUS_SUCCEEDED, response
        assert response.result.error_code == FollowJointTrajectory.Result.SUCCESSFUL, response
        arm.wait_for(lambda: arm.samples > initial_samples and
                     max(errors(arm.position, target)) < TOLERANCE, 5, 'Target not reached')
        assert max(errors(arm.position, before)) > 0.05
        gazebo_after = arm.gazebo_position(world) if world else None
        if world:
            assert max(errors(gazebo_after, target)) < TOLERANCE
            assert max(errors(gazebo_after, gazebo_before)) > 0.05
            assert max(errors(gazebo_after, arm.position)) < 0.002
        report('trajectory', robot=arm.namespace, error_code=response.result.error_code,
               initial_rad=before, target_rad=target, measured_ros_rad=arm.position,
               measured_gazebo_rad=gazebo_after, errors_rad=errors(arm.position, target),
               simulated_seconds=arm.stamp - initial_stamp,
               wall_seconds=time.monotonic() - started)
        for other in arms:
            if other is arm:
                continue
            assert max(errors(other.position, other.stationary_position)) < TOLERANCE
            report('independent_namespaces', moved=arm.namespace, stationary=other.namespace)
        arm.stationary_position = list(arm.position)
        assert arm.service('stop_traj_mode', Trigger).success


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('sides', choices=['left', 'right'], nargs='+')
    parser.add_argument('--world', choices=['empty', 'room_315_only'])
    args = parser.parse_args()
    rclpy.init()
    node = rclpy.create_node('mfja_motoros2_check')
    try:
        arms = [Arm(node, side) for side in args.sides]
        for arm in arms:
            arm.ready()
            arm.test_contract()
            arm.stationary_position = list(arm.position)
        verify_motion(arms, args.world)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
