#!/usr/bin/env python3
"""One slow turn on the spot, then stop and EXIT (replaces 'timeout ros2 topic pub', which
hung in run 2 and kept tab 4 from ever starting exploration).
  ros2 run drone_camonly turn --ros-args -p seconds:=13.0 -p rate:=0.5"""
import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node


def main():
    rclpy.init()
    n = Node('turn_once')
    secs = float(n.declare_parameter('seconds', 13.0).value)
    rate = float(n.declare_parameter('rate', 0.5).value)
    pub = n.create_publisher(Twist, '/cmd_vel', 10)
    t_end = time.monotonic() + 2.0                 # up to 2 s to find the bridge
    while pub.get_subscription_count() == 0 and time.monotonic() < t_end:
        time.sleep(0.1)
    cmd = Twist()
    cmd.angular.z = rate
    t_end = time.monotonic() + secs                # wall time: always ends
    while time.monotonic() < t_end:
        pub.publish(cmd)
        time.sleep(0.1)
    for _ in range(5):
        pub.publish(Twist())
        time.sleep(0.05)
    n.get_logger().info(f'turned {secs:.0f} s at {rate} rad/s')
    n.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
