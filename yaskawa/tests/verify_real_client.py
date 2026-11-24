#!/usr/bin/env python3
"""Run the original MFJA client using the MotoROS2 contract of the simulator."""

import argparse
import csv
from pathlib import Path
import subprocess
import time

import rclpy

from verify_motoros2 import Arm, TOLERANCE, errors, report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('side', choices=['left', 'right'])
    parser.add_argument('trajectory', type=Path)
    parser.add_argument('--world', choices=['empty', 'room_315_only'], default='room_315_only')
    args = parser.parse_args()
    with args.trajectory.open(newline='', encoding='utf-8') as stream:
        target = [float(value) for value in list(csv.reader(stream))[-1]]

    rclpy.init()
    node = rclpy.create_node('mfja_verify_original_client')
    try:
        arm = Arm(node, args.side)
        arm.ready()
        before = list(arm.position)
        start_stamp = arm.stamp
        started = time.monotonic()
        process = subprocess.Popen([
            'ros2', 'run', 'mfja_motoman_hc10', 'execute_trajectory.py',
            str(args.trajectory), '--robot', args.side, '--speed', '0.5',
        ], stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
        try:
            arm.wait_for(lambda: process.poll() is not None, 170, 'Original client timed out')
        finally:
            if process.poll() is None:
                process.terminate()
            output, _ = process.communicate(timeout=10)
            print(output, end='', flush=True)
        assert process.returncode == 0 and 'Main CSV Trajectory execution SUCCESSFUL!' in output
        arm.wait_for(lambda: max(errors(arm.position, target)) < TOLERANCE, 5, 'CSV target not reached')
        gazebo = arm.gazebo_position(args.world)
        assert max(errors(gazebo, target)) < TOLERANCE
        assert max(errors(gazebo, before)) > 0.05
        report('original_client', robot=arm.namespace, input_csv=args.trajectory.name,
               initial_rad=before, target_rad=target, measured_ros_rad=arm.position,
               measured_gazebo_rad=gazebo, errors_rad=errors(arm.position, target),
               simulated_seconds=arm.stamp - start_stamp, wall_seconds=time.monotonic() - started)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
