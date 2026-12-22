#!/usr/bin/env python3
"""
Exit when the simulation time reaches a number of seconds.

  ros2 run curb_sim stop_after.py 65

curb_following.launch.py starts it for its argument stop_after and ends the
whole launch when it exits, so that a recorded run ends by itself.
"""

import sys

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.utilities import remove_ros_args
from rosgraph_msgs.msg import Clock


def main(argv=None):
    arguments = remove_ros_args(sys.argv if argv is None else argv)[1:]
    try:
        limit = float(arguments[0])
    except (IndexError, ValueError):
        sys.exit('usage: stop_after.py <seconds of simulation time>')
    rclpy.init(args=argv)
    node = Node('stop_after')
    now = [0.0]

    def on_clock(message):
        now[0] = message.clock.sec + 1e-9 * message.clock.nanosec

    node.create_subscription(Clock, '/clock', on_clock, qos_profile_sensor_data)
    try:
        while rclpy.ok() and now[0] < limit:
            rclpy.spin_once(node, timeout_sec=0.5)
    except KeyboardInterrupt:
        return 0
    if now[0] >= limit:
        node.get_logger().info(f'{limit:g} s of simulation time are over')
    return 0


if __name__ == '__main__':
    sys.exit(main())
