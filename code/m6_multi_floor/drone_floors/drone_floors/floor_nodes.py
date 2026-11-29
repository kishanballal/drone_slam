#!/usr/bin/env python3
"""M6 versions of the M3 3D-map and victim-detector nodes that know which floor the drone is on.

floor_height_map : M3 height map, but the 'floor snap' (which pulls the floor to z = 0) is only
                   used on the ground floor and is frozen during a stair climb and upstairs.
floor_search_route: M4 search route, started again on each floor: the new floor's 2D map, its
                   own "already seen" path, and home = the landing spot next to the stairs.
floor_victims    : M3 victim detector, run on the current storey only (z made relative to its
                   floor, things hanging from above removed, so a victim under a low ceiling is
                   still a low object); pins are drawn on the floor where the victim was found.
"""
import os
import shutil

import numpy as np
import rclpy
from rclpy.qos import (QoSDurabilityPolicy, QoSHistoryPolicy, QoSProfile,
                       QoSReliabilityPolicy)
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Bool, Float32

from drone_floors.floors_core import floor_band, floor_number, ground_connected
from drone_floors.stairs_core import in_rect
from std_msgs.msg import Float32MultiArray
from drone_search.search_route_node import SearchRoute
from slam_drone_m3.height_map_node import HeightMapNode
from slam_drone_m3.victim_core import detect
from slam_drone_m3.victim_detector_node import VictimDetector

LATCHED = QoSProfile(reliability=QoSReliabilityPolicy.RELIABLE,
                     durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
                     history=QoSHistoryPolicy.KEEP_LAST, depth=1)


class FloorHeightMap(HeightMapNode):
    def __init__(self):
        super().__init__()
        self.snap_wanted = self.floor_snap
        self.floor_z, self.hold = 0.0, False
        self.create_subscription(Float32, '/drone/floor_z', self.on_floor, LATCHED)
        self.create_subscription(Bool, '/drone/height_hold', self.on_hold, 10)

    def update_snap(self):
        self.floor_snap = self.snap_wanted and self.floor_z < 0.5 and not self.hold

    def on_floor(self, msg):
        self.floor_z = float(msg.data)
        self.update_snap()

    def on_hold(self, msg):
        self.hold = bool(msg.data)
        self.update_snap()


class FloorVictims(VictimDetector):
    def __init__(self):
        super().__init__()
        self.floor_z = 0.0
        self.band = float(self.declare_parameter('storey_height', 2.8).value)
        self.found_floor = {}            # victim id -> floor level it was found on
        self.hold = False                # true while climbing / landing: no victims
        self.levels = [0.0]
        self.wells = []                  # stairwells found by the floor manager: never victims
        self.create_subscription(Float32, '/drone/floor_z', self.on_floor, LATCHED)
        self.create_subscription(Float32MultiArray, '/floors/stairwells', self.on_wells, LATCHED)
        self.create_subscription(Bool, '/drone/height_hold', self.on_hold, 10)

    def on_hold(self, msg):
        self.hold = bool(msg.data)

    def on_floor(self, msg):
        self.floor_z = float(msg.data)
        floor_number(self.levels, self.floor_z)

    def on_wells(self, msg):
        d = list(msg.data)
        self.wells = [tuple(d[i:i + 5]) for i in range(0, len(d) - 4, 5)]

    def step(self):
        if self.latest is None or self.latest.width == 0:
            return
        if self.hold:
            self.latest = None
            return
        pts = point_cloud2.read_points_numpy(self.latest, field_names=('x', 'y', 'z')).astype(np.float64)
        self.latest = None
        rel = ground_connected(floor_band(pts, self.floor_z, self.band))
        rel = rel[rel[:, 2] >= 0.1]      # the detector expects the floor itself left out
        for w in self.wells:             # steps seen down the stairwell are not victims
            rel = rel[~in_rect(rel[:, :2], w)]
        victims, cands = detect(rel, self.P)
        for t in self.tracker.update(victims):
            self.found_floor[t['id']] = self.floor_z
            err = ''
            if self.truth:
                d = min(np.hypot(t['x'] - x, t['y'] - y) for x, y in self.truth)
                err = f', {d:.2f} m from nearest true victim'
            n = floor_number(self.levels, self.floor_z)
            self.get_logger().warn(f"VICTIM {t['id']} FOUND ({t['label']}) on floor {n} at "
                                   f"x={t['x']:.2f} y={t['y']:.2f}{err}")
            self.write_csv()
        self.publish_pins()
        self.publish_candidates(cands)

    def _marker(self, ns, mid, mtype, x, y, z, sx, sy, sz, rgba):
        if ns.startswith('victim_'):
            z += self.found_floor.get(mid, self.floor_z)
        elif ns.startswith('cand_'):
            z += self.floor_z
        return super()._marker(ns, mid, mtype, x, y, z, sx, sy, sz, rgba)


class FloorSearchRoute(SearchRoute):
    def __init__(self):
        super().__init__()
        self.floor_z = 0.0
        self.levels = [0.0]
        self.create_subscription(Float32, '/drone/floor_z', self.on_floor, LATCHED)

    def on_floor(self, msg):
        z = float(msg.data)
        if abs(z - self.floor_z) < 0.5:
            return
        old_n = floor_number(self.levels, self.floor_z)
        d = self.P['out_dir']
        for ext in ('txt', 'png'):          # keep the last floor's route files
            src = os.path.join(d, f'search_route.{ext}')
            if os.path.exists(src):
                shutil.copy(src, os.path.join(d, f'search_route_floor{old_n}.{ext}'))
        self.floor_z = z
        self.flown = []
        xy = self.pose()
        if xy is not None:
            self.P['home_xy'] = [xy[0], xy[1]]
        self.state = 'record'
        # the floor manager only announces the new floor once the drone is on solid floor next to
        # the stairs, so home (where the route ends and the drone lands) is never over the opening
        self.say(f'search route reset for floor {floor_number(self.levels, z)} '
                 f'(home = landing spot {self.P["home_xy"][0]:.1f}, {self.P["home_xy"][1]:.1f})')


def _spin(cls):
    rclpy.init()
    node = cls()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


def main_height_map():
    _spin(FloorHeightMap)


def main_victims():
    _spin(FloorVictims)


def main_search_route():
    _spin(FloorSearchRoute)
