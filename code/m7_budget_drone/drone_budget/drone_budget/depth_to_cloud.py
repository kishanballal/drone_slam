#!/usr/bin/env python3
"""M7: turn the depth camera into the point cloud the M3 3D map + victim detector already use.

Subscribes : /camera/depth_image + /camera/camera_info  (from camera_guard's bridge)
Publishes  : /camera/points (sensor_msgs/PointCloud2, frame camera_optical)

Budget computer (Raspberry Pi 5) limits, on purpose:
  * only every `every_n`-th depth frame (5 Hz camera -> 2.5 Hz clouds)
  * every `stride`-th pixel (320x240 -> 80x60 = 4800 points per cloud)
  * stereo noise that grows with distance, and nothing used beyond `max_depth`
"""
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image, PointCloud2
from sensor_msgs_py import point_cloud2

from drone_budget.depth_core import depth_array, depth_to_points, pixel_rays


class DepthToCloud(Node):
    def __init__(self):
        super().__init__('depth_to_cloud')
        p = self.declare_parameter
        p('depth_topic', '/camera/depth_image')
        p('info_topic', '/camera/camera_info')
        p('cloud_topic', '/camera/points')
        p('frame_id', 'camera_optical')
        p('stride', 4)
        p('every_n', 2)
        p('min_depth', 0.35)
        p('max_depth', 6.0)
        p('noise_a', 0.003)
        p('noise_b', 0.005)
        g = lambda n: self.get_parameter(n).value  # noqa: E731
        self.P = {n: g(n) for n in ('frame_id', 'stride', 'every_n', 'min_depth', 'max_depth',
                                    'noise_a', 'noise_b')}
        self.rays = None
        self.size = None
        self.count = 0
        self.sent = 0
        self.rng = np.random.default_rng(7)
        self.pub = self.create_publisher(PointCloud2, g('cloud_topic'), qos_profile_sensor_data)
        self.create_subscription(CameraInfo, g('info_topic'), self.on_info, qos_profile_sensor_data)
        self.create_subscription(Image, g('depth_topic'), self.on_depth, qos_profile_sensor_data)
        self.create_timer(10.0, self.report)
        self.get_logger().info(f"depth camera -> {g('cloud_topic')}: every {self.P['every_n']}. frame, "
                               f"every {self.P['stride']}. pixel, {self.P['min_depth']}-"
                               f"{self.P['max_depth']} m, stereo noise on")

    def on_info(self, msg):
        size = (msg.width, msg.height)
        if self.rays is not None and size == self.size:
            return
        fx, fy, cx, cy = msg.k[0], msg.k[4], msg.k[2], msg.k[5]
        if fx <= 0 or fy <= 0:
            return
        self.size = size
        self.rays = pixel_rays(fx, fy, cx, cy, msg.width, msg.height, int(self.P['stride']))
        self.get_logger().info(f'camera {msg.width}x{msg.height}, fx {fx:.0f}: '
                               f'{self.rays[0].size} points per cloud')

    def on_depth(self, msg):
        self.count += 1
        if self.rays is None or self.count % max(1, int(self.P['every_n'])):
            return
        if (msg.width, msg.height) != self.size:
            return
        depth = depth_array(bytes(msg.data), msg.encoding, msg.width, msg.height)
        pts = depth_to_points(depth, self.rays, self.P['min_depth'], self.P['max_depth'],
                              self.P['noise_a'], self.P['noise_b'], self.rng)
        msg_out = point_cloud2.create_cloud_xyz32(msg.header, pts)
        msg_out.header.frame_id = self.P['frame_id']
        self.pub.publish(msg_out)
        self.sent += 1

    def report(self):
        if self.rays is None:
            self.get_logger().warn('no /camera/camera_info yet (is camera_guard running?)')
        else:
            self.get_logger().info(f'{self.sent} clouds sent from {self.count} depth frames',
                                   throttle_duration_sec=30.0)


def main():
    rclpy.init()
    n = DepthToCloud()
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
