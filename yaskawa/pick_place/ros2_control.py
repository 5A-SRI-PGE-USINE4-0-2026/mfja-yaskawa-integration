"""PGE point-queue lifecycle and evidence of direct trajectory execution."""

from contextlib import contextmanager

from action_msgs.msg import GoalStatus, GoalStatusArray
from builtin_interfaces.msg import Duration
from controller_manager_msgs.srv import ListControllers, SwitchController
from industrial_msgs.msg import RobotStatus, TriState
from mfja_yaskawa_motoros2_sim import trajectory_checks
from motoros2_interfaces.msg import MotionReadyEnum
from motoros2_interfaces.srv import StartPointQueueMode
from rcl_interfaces.srv import GetParameters
from rclpy.qos import qos_profile_action_status_default
from std_srvs.srv import Trigger

from moveit_goal import JOINTS
from pick_place.gripper import GPIO, REQUESTS

MAX_TRAJECTORY_POINTS = 200
ARM = 'arm_controller'
ARM_TYPE = 'joint_trajectory_controller/JointTrajectoryController'
GRIPPER_TYPE = 'forward_command_controller/MultiInterfaceForwardCommandController'
ARM_INTERFACES = sorted(f'{joint}/{interface}' for joint in JOINTS for interface in ('position', 'velocity'))


class DirectControl:
    def __init__(self, moveit):
        self.moveit = moveit
        self.direct_action = moveit.path(f'{ARM}/follow_joint_trajectory')
        self.legacy_action = moveit.path('follow_joint_trajectory')
        self.goals = {name: {} for name in (self.direct_action, self.legacy_action)}
        self.status = None
        self.limits = None
        for name in self.goals:
            moveit.node.create_subscription(
                GoalStatusArray, f'{name}/_action/status',
                lambda message, action=name: self.on_goals(action, message),
                qos_profile_action_status_default,
            )
        moveit.node.create_subscription(RobotStatus, moveit.path('robot_status'), self.on_robot, 10)

    def on_goals(self, action, message):
        for item in message.status_list:
            self.goals[action][bytes(item.goal_info.goal_id.uuid).hex()] = item.status

    def on_robot(self, message):
        self.status = message

    def motion_possible(self):
        return self.status is not None and self.status.motion_possible.val == TriState.TRUE

    def controllers(self):
        result = self.moveit.call('controller_manager/list_controllers', ListControllers, ListControllers.Request())
        return {controller.name: controller for controller in result.controller}

    def switch(self, *, activate):
        request = SwitchController.Request(strictness=SwitchController.Request.STRICT, timeout=Duration(sec=5))
        if activate:
            request.activate_controllers = [ARM]
        else:
            request.deactivate_controllers = [ARM]
        result = self.moveit.call('controller_manager/switch_controller', SwitchController, request)
        if not result.ok:
            raise RuntimeError(f'PGE could not {"activate" if activate else "deactivate"} {ARM}.')

    @contextmanager
    def point_queue(self):
        gripper = None

        def controllers_ready():
            nonlocal gripper
            controllers = self.controllers()
            arm, gripper = controllers.get(ARM), controllers.get('gripper_controller')
            if arm is not None and (arm.state == 'active' or arm.type != ARM_TYPE):
                raise RuntimeError(f'Unexpected active controller or type before point queue: {arm}')
            return (arm is not None and arm.state == 'inactive'
                    and gripper is not None and gripper.state == 'active')

        self.moveit.wait(controllers_ready, 30)
        if (gripper.type != GRIPPER_TYPE
                or set(gripper.claimed_interfaces) != {f'{GPIO}/{name}' for name in REQUESTS}):
            raise RuntimeError('Expected the PGE gripper_controller to claim the three gripper GPIO commands.')
        rate, = self.moveit.call('controller_manager/get_parameters', GetParameters,
                                GetParameters.Request(names=['update_rate'])).values
        if rate.integer_value != 50:
            raise RuntimeError(f'Expected the PGE control rate of 50 Hz, received {rate.integer_value}.')
        description, = self.moveit.call('move_group/get_parameters', GetParameters,
                                       GetParameters.Request(names=['robot_description'])).values
        self.limits = trajectory_checks.joint_limits_from_urdf(description.string_value, JOINTS)
        mode = self.moveit.call('start_point_queue_mode', StartPointQueueMode, StartPointQueueMode.Request())
        if mode.result_code.value != MotionReadyEnum.READY:
            raise RuntimeError(f'MotoROS2 refused point queue: {mode.message}')
        try:
            self.switch(activate=True)
            active = self.controllers()[ARM]
            interfaces = sorted(active.claimed_interfaces)
            if active.state != 'active' or interfaces != ARM_INTERFACES:
                raise RuntimeError(f'Unexpected PGE controller state or interfaces: {active}')
            self.moveit.wait(self.motion_possible, 10)
            status_topics = [f'{action}/_action/status' for action in self.goals]
            self.moveit.wait(lambda: all(self.moveit.node.count_publishers(topic) == 1
                                         for topic in status_topics), 10)
            yield {'controller': ARM, 'controller_type': active.type, 'update_rate_hz': rate.integer_value,
                   'claimed_interfaces': interfaces,
                   'gripper_controller_type': gripper.type,
                   'gripper_claimed_interfaces': sorted(gripper.claimed_interfaces),
                   'direct_action': self.direct_action, 'legacy_action': self.legacy_action}
        finally:
            if self.controllers()[ARM].state == 'active':
                self.switch(activate=False)
            result = self.moveit.call('stop_traj_mode', Trigger, Trigger.Request())
            if not result.success:
                raise RuntimeError(f'MotoROS2 could not stop point queue: {result.message}')

    def execute(self, stage, planning_request, trajectory, *, check=None):
        def check_motion():
            if not self.motion_possible():
                raise RuntimeError(f'{stage}: MotoROS2 reports motion unavailable.')
            if check is not None:
                check()

        joint_trajectory = trajectory.joint_trajectory
        code, message = trajectory_checks.check_trajectory(
            joint_trajectory.joint_names, joint_trajectory.points, JOINTS,
            dict(zip(JOINTS, self.moveit.positions, strict=True)), max_points=MAX_TRAJECTORY_POINTS,
            limits=self.limits,
        )
        if code != trajectory_checks.INIT_TRAJ_OK:
            raise RuntimeError(f'{stage}: trajectory rejected before MoveIt execution: {message}')
        previous = {name: set(goals) for name, goals in self.goals.items()}
        moveit_goal = self.moveit.execute(trajectory, controller=ARM, check=check_motion)

        def received():
            return any(status == GoalStatus.STATUS_SUCCEEDED and goal not in previous[self.direct_action]
                       for goal, status in self.goals[self.direct_action].items())

        try:
            self.moveit.wait(received, 5)
        except TimeoutError as error:
            self.moveit.log(f'{stage}_execution_unconfirmed', moveit_goal=moveit_goal,
                            controller_action=self.direct_action, legacy_action=self.legacy_action,
                            observed_goals={name: {goal: status for goal, status in goals.items()
                                                   if goal not in previous[name]}
                                            for name, goals in self.goals.items()})
            raise RuntimeError(f'{stage}: no successful goal observed on {self.direct_action}.') from error
        sample = self.moveit.sample
        self.moveit.wait(lambda: self.moveit.sample > sample, 5)
        direct = {goal: status for goal, status in self.goals[self.direct_action].items()
                  if goal not in previous[self.direct_action]}
        legacy = sorted(set(self.goals[self.legacy_action]) - previous[self.legacy_action])
        final = dict(zip(joint_trajectory.joint_names, joint_trajectory.points[-1].positions, strict=True))
        target = [final[name] for name in JOINTS]
        measured = self.moveit.positions
        error = [actual - goal for actual, goal in zip(measured, target, strict=True)]
        self.moveit.log(f'{stage}_execution', planning_request=self.moveit.path(planning_request),
                        moveit_action=self.moveit.path('execute_trajectory'), moveit_goal=moveit_goal,
                        controller=ARM, controller_action=self.direct_action, controller_goals=direct,
                        legacy_action=self.legacy_action, legacy_goals=legacy, joint_target_rad=target,
                        joint_measured_rad=measured, joint_error_rad=error, joint_names=JOINTS,
                        max_joint_error_rad=max(map(abs, error)))
        if list(direct.values()) != [GoalStatus.STATUS_SUCCEEDED] or legacy or max(map(abs, error)) > 0.02:
            raise RuntimeError(f'{stage}: unexpected action goals or joint error; see execution trace.')
