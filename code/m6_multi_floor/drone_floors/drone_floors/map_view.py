#!/usr/bin/env python3
"""M6: a see-through copy of the 3D map for RViz (the real map and the saved .ply are untouched).

Roof cut away: only voxels below the current floor's ceiling are shown, like lifting the lid off
a doll's house, so you can see into the rooms (upstairs, the ceiling cut moves up with the drone).
Glass mode (/map_view/glass true, sent after exploration): the whole building without its roof
goes to the translucent display, so victim pins, the route and the climb path show through walls.

  /map_3d  ->  /map_3d_view        (solid display in m6.rviz, while exploring)
           ->  /map_3d_view_glass  (alpha 0.35 display in m6.rviz, after exploration)
Drone marker: /drone/marker, the drone drawn at its REAL height (PX4 altitude). The TF from rf2o is
flat (z = 0), so the TF axes / odometry arrows stay on the ground floor: upstairs (run 2) they
were hidden under the floor-2 slab and the drone looked gone.
"""
import math

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import (QoSDurabilityPolicy, QoSHistoryPolicy, QoSProfile,
                       QoSReliabilityPolicy)
from sensor_msgs.msg import PointCloud2
from px4_msgs.msg import VehicleLocalPosition
from rclpy.time import Time
from std_msgs.msg import Bool, Float32
from tf2_ros import Buffer, TransformListener
from geometry_msgs.msg import Point
from visualization_msgs.msg import Marker, MarkerArray

LATCHED = QoSProfile(reliability=QoSReliabilityPolicy.RELIABLE,
                     durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
                     history=QoSHistoryPolicy.KEEP_LAST, depth=1)


def keep_below(cloud, z_cut):
    """Copy of a PointCloud2 (x y z rgb, float32) with only the points under z_cut."""
    step = cloud.point_step
    raw = np.frombuffer(bytes(cloud.data), dtype=np.uint8).reshape(-1, step) if cloud.width else \
        np.zeros((0, step), np.uint8)
    z = raw[:, 8:12].copy().view(np.float32).ravel() if len(raw) else np.zeros(0, np.float32)
    sel = raw[z < z_cut]
    out = PointCloud2()
    out.header = cloud.header
    out.height, out.width = 1, len(sel)
    out.fields, out.is_bigendian = cloud.fields, cloud.is_bigendian
    out.point_step, out.row_step = step, step * len(sel)
    out.is_dense = cloud.is_dense
    out.data = sel.tobytes()
    return out


class MapView(Node):
    def __init__(self):
        super().__init__('map_view')
        self.cut = float(self.declare_parameter('ceiling_cut', 2.6).value)   # above each floor
        self.floor_z, self.top_floor, self.glass, self.last = 0.0, 0.0, False, None
        self.create_subscription(PointCloud2, '/map_3d', self.on_map, LATCHED)
        self.create_subscription(Float32, '/drone/floor_z', self.on_floor, LATCHED)
        self.create_subscription(Bool, '/map_view/glass', self.on_glass, LATCHED)
        self.pub = self.create_publisher(PointCloud2, '/map_3d_view', LATCHED)
        self.pub_glass = self.create_publisher(PointCloud2, '/map_3d_view_glass', LATCHED)
        self.alt = None
        self.tf = Buffer()
        TransformListener(self.tf, self)
        px4 = QoSProfile(reliability=QoSReliabilityPolicy.BEST_EFFORT,
                         durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
                         history=QoSHistoryPolicy.KEEP_LAST, depth=1)
        self.create_subscription(VehicleLocalPosition, '/fmu/out/vehicle_local_position_v1',
                                 self.on_pos, px4)
        self.pub_drone = self.create_publisher(MarkerArray, '/drone/marker', 10)
        self.create_timer(0.1, self.draw_drone)

    def on_pos(self, msg):
        self.alt = -float(msg.z)

    def draw_drone(self):
        if self.alt is None:
            return
        try:
            t = self.tf.lookup_transform('world', 'base_link', Time())
        except Exception:  # noqa: BLE001
            return
        x, y = t.transform.translation.x, t.transform.translation.y
        q = t.transform.rotation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        z = self.alt
        arr = MarkerArray()

        def mk(mid, mtype, px, py, pz, sx, sy, sz, rgb):
            m = Marker()
            m.header.frame_id = 'world'
            m.ns, m.id, m.type, m.action = 'drone', mid, mtype, Marker.ADD
            m.pose.position.x, m.pose.position.y, m.pose.position.z = px, py, pz
            m.pose.orientation.z, m.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
            m.scale.x, m.scale.y, m.scale.z = sx, sy, sz
            m.color.r, m.color.g, m.color.b, m.color.a = rgb[0], rgb[1], rgb[2], 1.0
            arr.markers.append(m)
            return m
        mk(0, Marker.CUBE, x, y, z, 0.35, 0.35, 0.12, (1.0, 0.1, 0.6))           # body
        for i, a in enumerate((0.785, 2.356, 3.927, 5.498)):                    # 4 rotors
            mk(1 + i, Marker.CYLINDER, x + 0.3 * math.cos(yaw + a), y + 0.3 * math.sin(yaw + a),
               z + 0.07, 0.25, 0.25, 0.03, (0.1, 0.1, 0.1))
        mk(5, Marker.ARROW, x, y, z, 0.5, 0.06, 0.06, (1.0, 0.1, 0.6))           # heading
        line = mk(6, Marker.LINE_LIST, 0.0, 0.0, 0.0, 0.02, 0.0, 0.0, (1.0, 0.1, 0.6))
        line.pose.orientation.z, line.pose.orientation.w = 0.0, 1.0
        line.points = [Point(x=x, y=y, z=self.floor_z), Point(x=x, y=y, z=z)]  # height above floor
        self.pub_drone.publish(arr)

    def on_floor(self, msg):
        self.floor_z = float(msg.data)
        self.top_floor = max(self.top_floor, self.floor_z)
        self.republish()

    def on_glass(self, msg):
        self.glass = bool(msg.data)
        self.get_logger().info('3D view: ' + ('see-through (glass)' if self.glass else 'solid'))
        self.republish()

    def on_map(self, msg):
        self.last = msg
        self.republish()

    def republish(self):
        if self.last is None:
            return
        empty = keep_below(self.last, -1e9)
        if self.glass:
            self.pub.publish(empty)
            self.pub_glass.publish(keep_below(self.last, self.top_floor + self.cut))
        else:
            self.pub_glass.publish(empty)
            self.pub.publish(keep_below(self.last, self.floor_z + self.cut))


def main():
    rclpy.init()
    node = MapView()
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
