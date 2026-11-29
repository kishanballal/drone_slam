#!/usr/bin/env python3
"""M8: depth camera -> /scan (takes the 2D LiDAR's place for slam_toolbox, Nav2 and exploration).

Subscribes : /camera/depth_image + /camera/camera_info, /fmu/out/vehicle_odometry (height + tilt)
Publishes  : /scan (sensor_msgs/LaserScan, frame camera_scan = M1's 2D LiDAR mount, 73 deg wide)

Each depth frame is turned into 3D points, levelled with PX4's roll/pitch, and only the points
at flight height (-0.4 .. +0.5 m around the drone, never the floor) are kept. The nearest one
in each 0.5 deg bin becomes that beam's range. No point in a bin = no return (inf), like a LiDAR
beam that hits nothing. Same stereo noise as the 3D map (depth_core).
"""
import math

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from nav_msgs.msg import Odometry
from sensor_msgs.msg import CameraInfo, Image, LaserScan

from drone_budget.depth_core import depth_array, depth_to_points, pixel_rays
from drone_camonly.camonly_core import band_scan, optical_to_base
from slam_drone_m3.map3d_core import level_rotation, roll_pitch_from_px4

try:
    from px4_msgs.msg import VehicleOdometry
except ImportError:
    VehicleOdometry = None


class DepthToScan(Node):
    def __init__(self):
        super().__init__('depth_to_scan')
        p = self.declare_parameter
        p('scan_topic', '/scan')
        p('frame_id', 'camera_scan')
        p('cam_xyz', [0.15, 0.0, 0.05])
        p('cam_pitch', 0.35)
        p('origin_xy', [0.12, 0.0])          # where M1 puts the scan frame (static TF)
        p('stride', 2)
        p('below', 0.4)
        p('above', 0.5)
        p('floor_min', 0.3)
        p('half_angle', 0.60)          # 69 deg: stays inside the 73 deg image on every row
        p('n_beams', 139)             # 0.5 deg beams
        p('range_min', 0.35)
        p('range_max', 5.0)
        p('noise_a', 0.003)
        p('noise_b', 0.005)
        g = lambda n: self.get_parameter(n).value  # noqa: E731
        self.P = {n: g(n) for n in ('frame_id', 'cam_xyz', 'cam_pitch', 'origin_xy', 'stride', 'below',
                                    'above', 'floor_min', 'half_angle', 'n_beams', 'range_min',
                                    'range_max', 'noise_a', 'noise_b')}
        self.rays = None
        self.size = None
        self.px4 = None
        self.odom_stamp = None
        self.sent = 0
        self.rng = np.random.default_rng(11)
        self.pub = self.create_publisher(LaserScan, g('scan_topic'), 10)
        self.create_subscription(CameraInfo, '/camera/camera_info', self.on_info, qos_profile_sensor_data)
        self.create_subscription(Image, '/camera/depth_image', self.on_depth, qos_profile_sensor_data)
        if VehicleOdometry is None:
            self.get_logger().error('px4_msgs not found: cannot level the scan')
        else:
            self.create_subscription(VehicleOdometry, '/fmu/out/vehicle_odometry', self.on_px4,
                                     qos_profile_sensor_data)
        # The scan gets the stamp of the newest odom -> base_link pose (like rf2o, whose odometry
        # carries the scan's own stamp), so SLAM always finds that exact transform in its cache.
        # Runs 1-3: stamping with the image time or 'now' made slam_toolbox drop nearly every
        # scan ('queue is full' / 'earlier than all the data in the transform cache').
        self.create_subscription(Odometry, '/odom', self.on_odom, 10)
        self.create_timer(15.0, self.report)
        self.get_logger().info(f"depth camera -> {g('scan_topic')} "
                               f"({math.degrees(2 * self.P['half_angle']):.0f} deg, "
                               f"{self.P['range_max']} m, frame {self.P['frame_id']})")

    def on_px4(self, msg):
        roll, pitch = roll_pitch_from_px4(*[float(v) for v in msg.q])
        z = float(msg.position[2])
        if all(map(math.isfinite, (roll, pitch, z))):
            self.px4 = (max(-z, 0.0), roll, pitch)

    def on_odom(self, msg):
        self.odom_stamp = msg.header.stamp

    def on_info(self, msg):
        if self.rays is not None and (msg.width, msg.height) == self.size:
            return
        fx, fy, cx, cy = msg.k[0], msg.k[4], msg.k[2], msg.k[5]
        if fx > 0 and fy > 0:
            self.size = (msg.width, msg.height)
            self.rays = pixel_rays(fx, fy, cx, cy, msg.width, msg.height, int(self.P['stride']))

    def on_depth(self, msg):
        if (self.rays is None or self.px4 is None or self.odom_stamp is None
                or (msg.width, msg.height) != self.size):
            return
        alt, roll, pitch = self.px4
        depth = depth_array(bytes(msg.data), msg.encoding, msg.width, msg.height)
        pts = depth_to_points(depth, self.rays, self.P['range_min'], self.P['range_max'] + 1.0,
                              self.P['noise_a'], self.P['noise_b'], self.rng).astype(np.float64)
        pts = optical_to_base(pts, self.P['cam_xyz'], self.P['cam_pitch'])
        pts = pts @ level_rotation(roll, pitch).T
        a = float(self.P['half_angle'])
        ranges, inc = band_scan(pts, alt, tuple(self.P['origin_xy']), self.P['below'], self.P['above'],
                                self.P['floor_min'], -a, a, int(self.P['n_beams']),
                                self.P['range_min'], self.P['range_max'])
        s = LaserScan()
        s.header.stamp = self.odom_stamp
        s.header.frame_id = self.P['frame_id']
        s.angle_min, s.angle_max, s.angle_increment = -a, a, float(inc)
        s.time_increment = 0.0
        s.scan_time = 0.2
        s.range_min, s.range_max = float(self.P['range_min']), float(self.P['range_max'])
        s.ranges = ranges.tolist()
        self.pub.publish(s)
        self.sent += 1

    def report(self):
        if self.rays is None:
            self.get_logger().warn('no camera yet (camera_guard bridge running?)')
        elif self.px4 is None:
            self.get_logger().warn('no PX4 odometry yet')
        elif self.odom_stamp is None:
            self.get_logger().warn('no /odom yet (flow_odom + laser_odom_to_px4)')
        else:
            self.get_logger().info(f'{self.sent} camera scans sent', throttle_duration_sec=60.0)


def main():
    rclpy.init()
    n = DepthToScan()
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
