#!/usr/bin/env python3
"""M8: 2D map from the camera scan + flow-sensor pose (replaces slam_toolbox for Build D).

Runs 1-4: slam_toolbox dropped almost every camera scan (its message filter never found a
matching transform), so the map stayed one patch and exploration had nothing to do.
This mapper takes the newest /odom pose for each scan, so nothing can be dropped.
No scan matching: the map is as good as the flow sensor (drift was < 0.12 m in runs 1-3),
which is also what a Pi 4 build would realistically run.

Subscribes : /scan (depth_to_scan), /odom (flow_odom -> laser_odom_to_px4)
Publishes  : /map (nav_msgs/OccupancyGrid, latched, 1 Hz). TF map -> odom is a static identity
             (m8_base.launch.py), so Nav2, explore_lite and the search route work unchanged.
"""
import array
import math

import rclpy
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import LaserScan

from drone_camonly.camonly_core import ScanGrid


class CamMapper(Node):
    def __init__(self):
        super().__init__('cam_mapper')
        p = self.declare_parameter
        p('size_m', 40.0)
        p('resolution', 0.05)
        p('scan_origin_xy', [0.12, 0.0])     # M1's static TF base_link -> camera_scan
        p('free_range', 5.0)
        p('publish_period', 1.0)
        g = lambda n: self.get_parameter(n).value  # noqa: E731
        self.grid = ScanGrid(g('size_m'), g('resolution'))
        self.origin_xy = tuple(g('scan_origin_xy'))
        self.free_range = float(g('free_range'))
        self.pose = None
        self.used = 0
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub = self.create_publisher(OccupancyGrid, '/map', latched)
        self.create_subscription(Odometry, '/odom', self.on_odom, 10)
        self.create_subscription(LaserScan, '/scan', self.on_scan, 10)
        self.create_timer(float(g('publish_period')), self.publish)
        self.get_logger().info(f"camera 2D map: {g('size_m'):.0f} x {g('size_m'):.0f} m at "
                               f"{g('resolution')} m, pose from /odom")

    def on_odom(self, m):
        q = m.pose.pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        self.pose = (m.pose.pose.position.x, m.pose.pose.position.y, yaw)

    def on_scan(self, s):
        if self.pose is None:
            return
        self.grid.add_scan(self.pose, s.ranges, s.angle_min, s.angle_increment,
                           self.free_range, self.origin_xy)
        self.used += 1

    def publish(self):
        if self.used == 0:
            self.get_logger().warn('no scans mapped yet (/scan + /odom?)', throttle_duration_sec=10.0)
            return
        g = self.grid
        m = OccupancyGrid()
        m.header.frame_id = 'map'
        m.header.stamp = self.get_clock().now().to_msg()
        m.info.resolution = g.res
        m.info.width = m.info.height = g.n
        m.info.origin.position.x = m.info.origin.position.y = g.origin
        m.info.origin.orientation.w = 1.0
        a = array.array('b')
        a.frombytes(g.occupancy().tobytes())
        m.data = a
        self.pub.publish(m)
        self.get_logger().info(f'camera 2D map: {self.used} scans mapped', throttle_duration_sec=30.0)


def main():
    rclpy.init()
    n = CamMapper()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    finally:
        n.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
