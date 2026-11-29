#!/usr/bin/env python3
"""M6: picks the flight height from the 3D map, 5 times a second.

Subscribes : /map_3d (latched voxels from the M3 height map), TF map -> base_link,
             /fmu/out/vehicle_local_position_v1 (altitude), /cmd_vel (direction for the look-ahead),
             /drone/floor_z (std_msgs/Float32, floor of the current storey; 0 if never set),
             /drone/height_hold (std_msgs/Bool: true while the stair climber owns the height)
Publishes  : /drone/altitude_target (std_msgs/Float32, map z), /drone/height_info (String)
Logs       : 'HEIGHT 1.50 -> 1.30 m: fly lower: ceiling 1.90 m above' when the reason changes
"""
import math

import numpy as np
import rclpy
from px4_msgs.msg import VehicleLocalPosition
from rclpy.node import Node
from rclpy.qos import (QoSDurabilityPolicy, QoSHistoryPolicy, QoSProfile,
                       QoSReliabilityPolicy)
from rclpy.time import Time
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from geometry_msgs.msg import Twist
from std_msgs.msg import Bool, Float32, String
from tf2_ros import Buffer, TransformListener

from drone_floors.height_core import HeightParams, RateLimiter, choose_height


class HeightNode(Node):
    def __init__(self):
        super().__init__('height_planner')
        d = HeightParams()
        p = {k: self.declare_parameter(k, getattr(d, k)).value
             for k in ('preferred', 'min_alt', 'max_alt', 'clear_below', 'clear_above',
                       'min_gap', 'radius')}
        self.params = HeightParams(**p)
        self.rate = RateLimiter(float(self.declare_parameter('climb_rate', 0.4).value))
        self.min_speed = float(self.declare_parameter('heading_min_speed', 0.1).value)
        self.pts = np.zeros((0, 3))
        self.floor_z = 0.0
        self.hold = False
        self.alt = None
        self.cmd_dir = None      # body-frame direction of the last /cmd_vel, None = hovering
        self.reason = ''
        self.tf = Buffer()
        TransformListener(self.tf, self)
        latched = QoSProfile(reliability=QoSReliabilityPolicy.RELIABLE,
                             durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
                             history=QoSHistoryPolicy.KEEP_LAST, depth=1)
        px4 = QoSProfile(reliability=QoSReliabilityPolicy.BEST_EFFORT,
                         durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
                         history=QoSHistoryPolicy.KEEP_LAST, depth=1)
        self.create_subscription(PointCloud2, '/map_3d', self.on_map, latched)
        self.create_subscription(VehicleLocalPosition, '/fmu/out/vehicle_local_position_v1',
                                 self.on_pos, px4)
        self.create_subscription(Float32, '/drone/floor_z', self.on_floor, latched)
        self.create_subscription(Bool, '/drone/height_hold', self.on_hold, 10)
        self.create_subscription(Twist, '/cmd_vel', self.on_cmd, 10)
        self.pub = self.create_publisher(Float32, '/drone/altitude_target', 10)
        self.pub_info = self.create_publisher(String, '/drone/height_info', 10)
        self.create_timer(0.2, self.tick)
        self.get_logger().info('height planner ready (preferred '
                               f'{self.params.preferred} m above the floor)')

    def on_map(self, msg):
        self.pts = point_cloud2.read_points_numpy(msg, field_names=('x', 'y', 'z'),
                                                  skip_nans=True).astype(np.float64)

    def on_pos(self, msg):
        self.alt = -float(msg.z)

    def on_cmd(self, msg):
        vx, vy = float(msg.linear.x), float(msg.linear.y)
        self.cmd_dir = math.atan2(vy, vx) if math.hypot(vx, vy) > self.min_speed else None

    def on_floor(self, msg):
        self.floor_z = float(msg.data)

    def on_hold(self, msg):
        self.hold = bool(msg.data)
        if self.hold:
            self.rate.value = None      # restart smoothly from wherever the climber leaves it

    def tick(self):
        if self.hold or self.alt is None:
            return
        try:
            t = self.tf.lookup_transform('world', 'base_link', Time())   # same frame as /map_3d
        except Exception:  # noqa: BLE001
            return
        x, y = t.transform.translation.x, t.transform.translation.y
        q = t.transform.rotation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        heading = yaw + (self.cmd_dir or 0.0)      # where /cmd_vel is taking the drone
        target, info = choose_height(self.pts, (x, y), heading, self.floor_z, self.alt, self.params)
        cmd = self.rate.step(target, 0.2)
        self.pub.publish(Float32(data=float(cmd)))
        kind = info['reason'].split(':')[0]          # open space / fly lower / fly higher / SQUEEZED
        if kind != self.reason:                     # log only when the kind of situation changes
            self.reason = kind
            self.get_logger().info(f"HEIGHT {self.alt:.2f} -> {target:.2f} m: {info['reason']}")
        self.pub_info.publish(String(data=f'{target:.2f} m, {self.reason}'))


def main():
    rclpy.init()
    node = HeightNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
