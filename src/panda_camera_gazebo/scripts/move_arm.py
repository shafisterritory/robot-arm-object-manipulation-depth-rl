#!/usr/bin/env python3
"""Move the Panda arm via the joint_trajectory controller.

Default target is the "ready" pose (arm reaching forward toward the table).

Usage:
    ros2 run panda_camera_gazebo move_arm.py                    # ready pose
    ros2 run panda_camera_gazebo move_arm.py 0 -0.785 0 -2.356 0 1.571 0.785
"""
import sys
import time

import rclpy
from rclpy.node import Node
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

READY = [0.0, -0.785, 0.0, -2.356, 0.0, 1.571, 0.785]


class Mover(Node):
    def __init__(self, positions, duration):
        super().__init__('move_arm')
        self.pub = self.create_publisher(
            JointTrajectory, '/panda_arm_controller/joint_trajectory', 10)
        self.timer = self.create_timer(0.5, lambda: self.send(positions, duration))

    def send(self, positions, duration):
        msg = JointTrajectory()
        msg.joint_names = [f'panda_joint{i}' for i in range(1, 8)]
        p = JointTrajectoryPoint()
        p.positions = list(positions)
        p.time_from_start.sec = int(duration)
        p.time_from_start.nanosec = int((duration % 1) * 1e9)
        msg.points = [p]
        self.pub.publish(msg)
        self.get_logger().info(f'Published pose: {positions}')
        self.destroy_timer(self.timer)


def main():
    rclpy.init()
    if len(sys.argv) >= 8:
        positions = [float(x) for x in sys.argv[1:8]]
    else:
        positions = READY
        print('No target given; using READY pose:', READY)
    node = Mover(positions, duration=4.0)
    end = time.time() + 2.0
    while rclpy.ok() and time.time() < end:
        rclpy.spin_once(node, timeout_sec=0.1)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
