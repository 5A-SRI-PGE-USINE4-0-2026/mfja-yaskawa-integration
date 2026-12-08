"""Apply the PGE simulated gripper's GPIO state to the physical Gazebo fingers."""

import argparse

from control_msgs.msg import DynamicJointState
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import Float64

from pick_place.gripper import GPIO, REQUESTS, is_set


class GazeboGripper(Node):
    def __init__(self, namespace):
        super().__init__('gazebo_gripper', namespace=namespace)
        self.previous = set()
        self.command = self.create_publisher(Float64, 'pick/gripper_command', 10)
        self.create_subscription(
            DynamicJointState, 'joint_state_broadcaster/dynamic_joint_states', self.on_gpio, 10)

    def on_gpio(self, message):
        if GPIO not in message.joint_names:
            return
        values = message.interface_values[message.joint_names.index(GPIO)]
        states = dict(zip(values.interface_names, values.values))
        asserted = {name for name in REQUESTS if is_set(states, name)}
        rising = asserted - self.previous
        self.previous = asserted
        if len(asserted) != 1 or not rising:
            return
        request = next(iter(rising))
        position = 0.0 if request == 'close' else 0.04
        self.command.publish(Float64(data=position))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('namespace')
    args = parser.parse_args()
    rclpy.init()
    node = GazeboGripper(args.namespace)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
