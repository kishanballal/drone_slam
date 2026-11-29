#!/usr/bin/env python3
"""M6: 2D-scan filter. /scan_raw (Gazebo bridge) -> /scan (slam_toolbox, rf2o, Nav2).

Beams that end on structure hanging from above (a dropped ceiling, a beam, a slab edge) with
nothing standing under it in the 3D map are removed (range = inf). Walls, furniture, people and
anything the 3D map has not seen yet are kept unchanged.
Run 3 in Gazebo: as the drone pitched, the 2D LiDAR hit the low ceiling's edge, slam_toolbox drew
a wall across the room's door side and the room behind it was never explored.
During a stair climb (/drone/height_hold true) the scan is passed through untouched.
"""
import math

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import (QoSDurabilityPolicy, QoSHistoryPolicy, QoSProfile,
                       QoSReliabilityPolicy)
from rclpy.time import Time
from sensor_msgs.msg import LaserScan, PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Bool, Float32, Float32MultiArray
from tf2_ros import Buffer, TransformListener

from drone_floors.floors_core import OverhangGrid
from drone_floors.stairs_core import in_rect

LATCHED = QoSProfile(reliability=QoSReliabilityPolicy.RELIABLE,
                     durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
                     history=QoSHistoryPolicy.KEEP_LAST, depth=1)


class ScanFilter(Node):
    def __init__(self):
        super().__init__('scan_overhang_filter')
        self.map_frame = self.declare_parameter('map_frame', 'world').value
        self.grid, self.pts, self.floor_z, self.hold = None, None, 0.0, False
        self.dropped = self.total = 0
        self.drop_xy = []                 # where removed beams ended (for the log)
        self.wells = []                   # stairwells found by the floor manager: never filtered
        self.tf = Buffer()
        TransformListener(self.tf, self)
        self.pub = self.create_publisher(LaserScan, '/scan', 10)
        self.create_subscription(LaserScan, '/scan_raw', self.on_scan, 10)
        self.create_subscription(PointCloud2, '/map_3d', self.on_map, LATCHED)
        self.create_subscription(Float32, '/drone/floor_z', self.on_floor, LATCHED)
        self.create_subscription(Bool, '/drone/height_hold', self.on_hold, 10)
        self.create_subscription(Float32MultiArray, '/floors/stairwells', self.on_wells, LATCHED)
        self.create_timer(10.0, self.report)
        self.get_logger().info('scan filter ready: /scan_raw -> /scan (beams on overhangs removed)')

    def on_map(self, msg):
        self.pts = point_cloud2.read_points_numpy(msg, field_names=('x', 'y', 'z'),
                                                  skip_nans=True).astype(np.float64)
        self.grid = OverhangGrid(self.pts, self.floor_z)

    def on_floor(self, msg):
        self.floor_z = float(msg.data)
        if self.pts is not None:
            self.grid = OverhangGrid(self.pts, self.floor_z)

    def on_hold(self, msg):
        self.hold = bool(msg.data)

    def on_wells(self, msg):
        d = list(msg.data)
        self.wells = [tuple(d[i:i + 5]) for i in range(0, len(d) - 4, 5)]

    def report(self):
        if self.dropped:
            xy = np.vstack(self.drop_xy)
            self.get_logger().info(
                f'SCAN FILTER: {self.dropped} of {self.total} beams hit only an overhang (low '
                f'ceiling / beam) in the last 10 s: removed. They ended in x {xy[:, 0].min():.1f}'
                f'..{xy[:, 0].max():.1f}, y {xy[:, 1].min():.1f}..{xy[:, 1].max():.1f}')
        self.dropped = self.total = 0
        self.drop_xy = []
        self.drop_xy = []                 # where removed beams ended (for the log)
        self.wells = []                   # stairwells found by the floor manager: never filtered

    def on_scan(self, msg):
        if self.grid is None or self.hold:
            self.pub.publish(msg)
            return
        try:
            t = self.tf.lookup_transform(self.map_frame, msg.header.frame_id, Time())
        except Exception:  # noqa: BLE001
            self.pub.publish(msg)
            return
        r = np.asarray(msg.ranges, np.float64)
        a = msg.angle_min + np.arange(len(r)) * msg.angle_increment
        q = t.transform.rotation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        ok = np.isfinite(r) & (r >= msg.range_min) & (r <= msg.range_max)
        idx = np.nonzero(ok)[0]
        xy = np.c_[t.transform.translation.x + r[idx] * np.cos(yaw + a[idx]),
                   t.transform.translation.y + r[idx] * np.sin(yaw + a[idx])]
        m = self.grid.drop_mask(xy)
        for w in self.wells:
            m &= ~in_rect(xy, w)
        drop = idx[m]
        self.total += len(idx)
        if len(drop):
            self.dropped += len(drop)
            self.drop_xy.append(xy[m])
            r[drop] = float('inf')
            msg.ranges = r.astype(np.float32).tolist()
        self.pub.publish(msg)


def main():
    rclpy.init()
    node = ScanFilter()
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
