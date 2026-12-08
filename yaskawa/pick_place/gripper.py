"""Gripper requests through gripper_controller, as mfja_yaskawa_bringup/scripts/gripper.py does.

The gripper reacts when a request (init, open, close) goes from 0 to 1, and the robot controller
never resets it, so each request is a pulse: set it to 1 until it reads 1, keep it for a moment,
then set every request back to 0. The states are read back on
<ns>/joint_state_broadcaster/dynamic_joint_states. The same commands reach the mock hardware and,
on the real arm, the MotoROS2 outputs through motoros2_hw_interfaces/GPIOSystem.
"""

import math
import time

import rclpy
from control_msgs.msg import DynamicJointState
from std_msgs.msg import Float64MultiArray

GPIO = 'gripper'
REQUESTS = ('init', 'open', 'close')  # same order as interface_names of gripper_controller


def command_vector(request=None):
    """[init, open, close] with 1.0 for `request` and 0.0 elsewhere."""
    return [1.0 if name == request else 0.0 for name in REQUESTS]


def is_set(states, name):
    value = states.get(name, math.nan)
    return not math.isnan(value) and value >= 0.5


class GripperClient:

    def __init__(self, node, namespace):
        self.node = node
        self.namespace = namespace
        self.states = None
        self.publisher = node.create_publisher(
            Float64MultiArray, f'/{namespace}/gripper_controller/commands', 10)
        node.create_subscription(
            DynamicJointState, f'/{namespace}/joint_state_broadcaster/dynamic_joint_states',
            self._on_states, 10)

    def _on_states(self, msg):
        if GPIO in msg.joint_names:
            values = msg.interface_values[msg.joint_names.index(GPIO)]
            self.states = dict(zip(values.interface_names, values.values))

    def send(self, values):
        self.publisher.publish(Float64MultiArray(data=list(values)))

    def _wait_until(self, condition, timeout, values=None):
        """Spin until condition(states) is true; re-send `values` every 0.2 s if given."""
        end = time.monotonic() + timeout
        last_send = -math.inf
        while time.monotonic() < end:
            if values is not None and time.monotonic() - last_send > 0.2:
                self.send(values)
                last_send = time.monotonic()
            rclpy.spin_once(self.node, timeout_sec=0.05)
            if self.states is not None and condition(self.states):
                return True
        return False

    def ready(self, timeout):
        """True once gripper_controller listens and the gripper states are received."""
        end = time.monotonic() + timeout
        while self.publisher.get_subscription_count() == 0 and time.monotonic() < end:
            rclpy.spin_once(self.node, timeout_sec=0.05)
        if self.publisher.get_subscription_count() == 0:
            return False
        return self._wait_until(lambda s: all(n in s for n in REQUESTS),
                                max(0.0, end - time.monotonic()))

    def pulse(self, request, hold, timeout):
        """Send one request as a pulse; raise RuntimeError if a step is not read back."""
        released = command_vector()
        try:
            if is_set(self.states or {}, request) and not self._wait_until(
                    lambda s: not is_set(s, request), timeout, released):
                raise RuntimeError(f'Gripper: "{request}" still reads 1 after {timeout} s.')
            if not self._wait_until(lambda s: is_set(s, request), timeout,
                                    command_vector(request)):
                raise RuntimeError(f'Gripper: "{request}" did not read 1 within {timeout} s.')
            end = time.monotonic() + hold
            while time.monotonic() < end:
                rclpy.spin_once(self.node, timeout_sec=0.05)
            if not self._wait_until(lambda s: not any(is_set(s, n) for n in REQUESTS),
                                    timeout, released):
                raise RuntimeError(f'Gripper: requests did not read 0 within {timeout} s.')
        except BaseException:
            self.send(released)
            raise
