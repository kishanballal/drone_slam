#!/usr/bin/env python3
"""M6: notices the stairs in the 3D map and flies the drone up (and later down) along them.

  ros2 topic pub --once /floors/climb std_msgs/msg/Empty "{}"    -> go to the next floor
  ros2 topic pub --once /floors/descend std_msgs/msg/Empty "{}"  -> back down the same stairs
While it flies it owns the height (/drone/height_hold = true) and steers with
/drone/position_target (the bridge's position mode). On the new floor it
  - publishes the new floor level on /drone/floor_z (latched): the height planner, 3D map and
    victim detector switch to that storey,
  - resets slam_toolbox so the 2D map, Nav2 and exploration start fresh for this floor.
Markers /floors/markers: the stairs it found (box + text) and the climb path.
Climb: the drone flies to a point sliding smoothly along the path (x, y, z together). At the top
it moves off the stairwell to solid floor it has seen in the 3D map, then announces the new floor.
Frames: slam_toolbox's 'map' starts again on every floor (new 2D map), and a new map starts where
the drone's odometry is, which may have drifted (run 8: floor 2 came out turned 25 deg). So this
node publishes 'world' -> 'map' (static TF): identity on floor 1, and at each 2D-map reset the
old map -> odom correction, so 'world' stays the same fixed frame on every floor. The 3D map,
victims, height planner and RViz use 'world'; Nav2 and the search route use 'map' (this floor).
Logs: 'STAIRS FOUND ...', 'CLIMBING ...', 'off the stairs ...', 'FLOOR 2 REACHED ...', 'NO STAIRS FOUND ...'
"""
import math

import numpy as np
import rclpy
from geometry_msgs.msg import Point, PoseStamped
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from px4_msgs.msg import VehicleLocalPosition
from rclpy.node import Node
from rclpy.qos import (QoSDurabilityPolicy, QoSHistoryPolicy, QoSProfile,
                       QoSReliabilityPolicy)
from rclpy.time import Time
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Bool, Empty, Float32, String
from geometry_msgs.msg import TransformStamped
from tf2_ros import Buffer, StaticTransformBroadcaster, TransformListener
from visualization_msgs.msg import Marker, MarkerArray

from drone_floors.floors_core import floor_number
from drone_floors.stairs_core import (Pursuit, StairParams, best_climb_path, ceiling_from_map,
                                      find_stairs, floor_level_near, profile_from_map, safe_spot,
                                      stair_rect)
from std_msgs.msg import Float32MultiArray

try:
    from slam_toolbox.srv import Pause, Reset
except ImportError:  # older slam_toolbox: reset by hand (printed in the log)
    Pause = Reset = None


class FloorManager(Node):
    def __init__(self):
        super().__init__('floor_manager')
        g = lambda n, v: self.declare_parameter(n, v).value  # noqa: E731
        self.params = StairParams(clearance=float(g('clearance', 1.2)),
                                  preferred=float(g('preferred', 1.5)))
        self.reach_xy = float(g('reach_xy', 0.35))
        self.reach_z = float(g('reach_z', 0.2))
        self.climb_rate = float(g('climb_rate', 0.3))     # m/s along the climb path (smooth)
        self.lead = float(g('lead', 0.5))                 # carrot waits if the drone is this far behind
        self.search_time = float(g('search_time', 30.0))
        self.stall_time = float(g('stall_time', 25.0))   # no progress this long -> stop the climb
        self.reset_slam = bool(g('reset_slam', True))
        self.floor_z = 0.0
        self.levels = [0.0]
        self.pts = np.zeros((0, 3))
        self.alt = None
        self.path, self.mode, self.pursuit = [], 'IDLE', None
        self.search_t = 0.0
        self.search_ticks = 0
        self.stairs_by_floor = {}
        self.nav = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.nav_done = None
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
        self.create_subscription(Empty, '/floors/climb', lambda _m: self.start('UP'), 10)
        self.create_subscription(Empty, '/floors/descend', lambda _m: self.start('DOWN'), 10)
        self.pub_floor = self.create_publisher(Float32, '/drone/floor_z', latched)
        self.pub_hold = self.create_publisher(Bool, '/drone/height_hold', 10)
        self.pub_alt = self.create_publisher(Float32, '/drone/altitude_target', 10)
        self.pub_target = self.create_publisher(PoseStamped, '/drone/position_target', 10)
        self.pub_status = self.create_publisher(String, '/floors/status', latched)
        self.pub_markers = self.create_publisher(MarkerArray, '/floors/markers', latched)
        # stairwells found so far, 5 numbers each (cx, cy, direction, half length, half width):
        # the victim detector leaves them out (run 2: the stair top seen from floor 2 was a 'victim')
        self.pub_wells = self.create_publisher(Float32MultiArray, '/floors/stairwells', latched)
        self.reset_cli = self.create_client(Reset, '/slam_toolbox/reset') if Reset else None
        self.pause_cli = (self.create_client(Pause, '/slam_toolbox/pause_new_measurements')
                          if Pause else None)
        self.slam_paused = False
        self.static_tf = StaticTransformBroadcaster(self)
        self.world_map = (0.0, 0.0, 0.0)    # x, y, yaw of 'map' in 'world'
        self.send_world_map()
        self.pub_floor.publish(Float32(data=0.0))
        self.status('floor manager ready: floor 1 (z 0.0 m)')
        self.create_timer(0.1, self.tick)

    # ------------------------------------------------------------------ inputs
    def on_map(self, msg):
        self.pts = point_cloud2.read_points_numpy(msg, field_names=('x', 'y', 'z'),
                                                  skip_nans=True).astype(np.float64)

    def on_pos(self, msg):
        self.alt = -float(msg.z)

    def send_world_map(self):
        x, y, yaw = self.world_map
        t = TransformStamped()
        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id, t.child_frame_id = 'world', 'map'
        t.transform.translation.x, t.transform.translation.y = float(x), float(y)
        t.transform.rotation.z, t.transform.rotation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        self.static_tf.sendTransform(t)

    def to_map(self, x, y):
        """world -> this floor's 'map' (Nav2 goals and the bridge's position target)."""
        mx, my, yaw = self.world_map
        dx, dy = x - mx, y - my
        return (dx * math.cos(yaw) + dy * math.sin(yaw), -dx * math.sin(yaw) + dy * math.cos(yaw))

    def keep_world_before_reset(self):
        """The new 2D map will start at the odometry frame: world -> new map = world -> old map
        composed with old map -> odom."""
        try:
            t = self.tf.lookup_transform('map', 'odom', Time())
        except Exception as e:  # noqa: BLE001
            self.status(f'could not read map -> odom before the reset ({e}): floor 2 may be '
                        'turned against floor 1', warn=True)
            return
        q = t.transform.rotation
        dyaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        dx, dy = t.transform.translation.x, t.transform.translation.y
        x, y, yaw = self.world_map
        self.world_map = (x + dx * math.cos(yaw) - dy * math.sin(yaw),
                          y + dx * math.sin(yaw) + dy * math.cos(yaw), yaw + dyaw)
        self.send_world_map()
        self.status(f'fixed frame kept: map -> odom was ({dx:.2f}, {dy:.2f}, '
                    f'{math.degrees(dyaw):.1f} deg)')

    def status(self, text, warn=False):
        # rclpy: one log call site may not switch severity (run 3 crashed here) -> two call sites
        if warn:
            self.get_logger().warning(text)
        else:
            self.get_logger().info(text)
        self.pub_status.publish(String(data=text))

    def pose(self):
        try:
            t = self.tf.lookup_transform('world', 'base_link', Time())   # same frame as /map_3d
            return t.transform.translation.x, t.transform.translation.y
        except Exception:  # noqa: BLE001
            return None

    # ------------------------------------------------------------------ start
    def start(self, direction):
        if self.mode != 'IDLE':
            self.status(f'busy ({self.mode}), ignoring {direction}', warn=True)
            return
        if direction == 'DOWN':
            below = [f for f in self.stairs_by_floor if f < self.floor_z - 0.5]
            if not below:
                self.status('DESCEND: no stairs flown up yet, nothing to go back down', warn=True)
                return
            f = max(below)
            path = list(reversed(self.stairs_by_floor[f]['path']))
            self.begin(path, 'DOWN', f)
            return
        self.mode, self.search_t, self.search_ticks = 'SEARCH', 0.0, 0
        self.status(f'looking for stairs on this floor (z {self.floor_z:.1f} m) in the 3D map...')

    def begin(self, path, mode, next_floor):
        """First Nav2 takes the drone to the foot (or head) of the stairs, then the climb starts."""
        self.path, self.climb_mode, self.next_floor = path, mode, next_floor
        self.draw(path)
        x, y, _z = path[0]
        if not self.nav.wait_for_server(timeout_sec=2.0):
            self.status('Nav2 not available: flying straight to the stairs', warn=True)
            self.start_climb()
            return
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        gx, gy = self.to_map(x, y)
        goal.pose.pose.position.x, goal.pose.pose.position.y = float(gx), float(gy)
        d = math.atan2(path[1][1] - y, path[1][0] - x) - self.world_map[2]
        goal.pose.pose.orientation.z, goal.pose.pose.orientation.w = math.sin(d / 2), math.cos(d / 2)
        self.mode = 'APPROACH'
        self.status(f'flying to the {"foot" if mode == "UP" else "head"} of the stairs '
                    f'({x:.1f}, {y:.1f}) with Nav2')
        self.nav.send_goal_async(goal).add_done_callback(self.on_goal)

    def on_goal(self, fut):
        h = fut.result()
        if not h.accepted:
            self.status('Nav2 refused the stairs goal: flying straight there', warn=True)
            self.start_climb()
            return
        h.get_result_async().add_done_callback(lambda _f: self.start_climb())

    def start_climb(self):
        mode = self.climb_mode
        self.mode = mode
        self.pursuit = Pursuit(self.path, self.climb_rate, self.lead)
        self.pub_hold.publish(Bool(data=True))
        self.last_progress = self.get_clock().now()
        self.start_xy = self.pose()
        self.set_slam_pause(True)   # 2D map frozen: the new floor must not be matched to this map
        self.status(f"CLIMBING {'up' if mode == 'UP' else 'down'} the stairs: "
                    f'{len(self.path)} waypoints, to floor level z {self.next_floor:.1f} m')

    # ------------------------------------------------------------------ loop
    def tick(self):
        if self.mode == 'SPOT_WAIT':
            self.spot_t += 1
            if self.spot_t % 10 == 1:
                self.try_spot()
            return
        if self.mode == 'SEARCH':
            self.search_t += 0.1
            self.search_ticks += 1
            if self.search_ticks % 10 == 1:                 # try once a second
                s = find_stairs(self.pts, self.floor_z, self.params)
                if s:
                    path, shift = best_climb_path(
                        s, self.floor_z, profile_from_map(self.pts, self.floor_z, None, s),
                        self.params, ceiling_from_map(self.pts, self.floor_z, None, s))
                    if path and abs(shift) > 0.05:
                        self.status(f'climb line moved {shift:+.1f} m sideways, to the middle '
                                    'of the opening above')
                    if not path:
                        self.mode = 'IDLE'
                        self.status('NO STAIRS FOUND: stairs seen but no safe way up (the opening '
                                    'above is too small for the drone)', warn=True)
                        return
                    s['path'] = path
                    self.stairs_by_floor[self.floor_z] = s
                    self.pub_wells.publish(Float32MultiArray(data=[
                        float(v) for st in self.stairs_by_floor.values()
                        for v in stair_rect(st, 0.5)]))
                    self.status(
                        f"STAIRS FOUND: {s['rise']:.1f} m rise, {s['width']:.1f} m wide, heading "
                        f"{math.degrees(s['direction']):.0f} deg, bottom at "
                        f"({s['bottom'][0]:.1f}, {s['bottom'][1]:.1f}), opening above -> floor "
                        f"z {s['next_floor_z']:.1f} m")
                    self.begin(path, 'UP', s['next_floor_z'])
                elif self.search_t > self.search_time:
                    self.mode = 'IDLE'
                    self.status('NO STAIRS FOUND on this floor (need steps with an opening '
                                'above them in the 3D map)', warn=True)
            return
        if self.mode not in ('UP', 'DOWN', 'EXIT') or self.alt is None:
            return
        xy = self.pose()
        if xy is None:
            return
        # smooth: fly to a carrot sliding along the path, x, y and z together
        (tx, ty, tz), moved, done = self.pursuit.step((xy[0], xy[1], self.alt), 0.1)
        self.pub_alt.publish(Float32(data=float(tz)))
        p = PoseStamped()
        p.header.frame_id = 'map'
        p.header.stamp = self.get_clock().now().to_msg()
        mx, my = self.to_map(tx, ty)
        p.pose.position.x, p.pose.position.y = float(mx), float(my)
        p.pose.orientation.w = 1.0
        self.pub_target.publish(p)
        if moved:
            self.last_progress = self.get_clock().now()
        if done:
            if self.mode == 'EXIT':
                self.finish_arrive()
            else:
                self.arrive()
        elif (self.get_clock().now() - self.last_progress).nanoseconds * 1e-9 > self.stall_time:
            self.abort(xy)

    def abort(self, xy):
        """No progress: give up safely. Back to the last floor's flying height, 2D map running."""
        if self.mode == 'EXIT':             # already up: just stay where it is
            self.status('could not reach the landing spot: staying at the head of the stairs',
                        warn=True)
            self.finish_arrive()
            return
        x, y, z = self.pursuit.at(self.pursuit.s)
        self.status(f'CLIMB STUCK {self.pursuit.s:.1f}/{self.pursuit.length:.1f} m along the '
                    f'path: drone at '
                    f'({xy[0]:.1f}, {xy[1]:.1f}, {self.alt:.1f} m), wanted ({x:.1f}, {y:.1f}, '
                    f'{z:.1f} m). Stopping the climb.', warn=True)
        self.mode = 'IDLE'
        self.pub_alt.publish(Float32(data=float(self.floor_z + self.params.preferred)))
        self.pub_hold.publish(Bool(data=False))
        self.set_slam_pause(False)

    def arrive(self):
        """End of the stairs. Measure the new floor, then move off the stairwell to solid floor
        (run 2: home was the head of the stairs, above the opening, and the landing fell down it)."""
        self.old_floor = self.floor_z
        new = self.next_floor
        xy = self.pose()
        if xy is not None and self.next_floor > self.old_floor:      # measure the real floor
            new = floor_level_near(self.pts, xy, self.next_floor)
        self.new_floor = new
        self.spot_tries = 0
        self.mode = 'SPOT_WAIT'           # tick() looks for the landing spot once a second
        self.spot_t = 0

    def try_spot(self):
        """The new floor is still thin in the 3D map right after the climb (runs 8 + 9: nothing
        found in 8 s, the full map later had good spots): hover and retry for ~20 s, and after
        8 s accept floor seen under 70% of the spot instead of 92%."""
        new, xy = self.new_floor, self.pose()
        stairs = self.stairs_by_floor.get(min(self.old_floor, self.next_floor))
        sup = 0.92 if self.spot_tries < 8 else 0.7
        spot = safe_spot(self.pts, new, stairs, xy, min_support=sup) if (stairs and xy) else None
        self.spot_tries += 1
        if spot is None:
            if self.spot_tries >= 20:
                self.status('no clear solid floor found next to the stairs: staying here',
                            warn=True)
                self.finish_arrive()
            return
        z = new + self.params.preferred
        self.pursuit = Pursuit([(xy[0], xy[1], self.alt), (spot[0], spot[1], z)],
                               self.climb_rate, self.lead)
        self.mode = 'EXIT'
        self.last_progress = self.get_clock().now()
        self.status(f'off the stairs: moving to solid floor at ({spot[0]:.1f}, {spot[1]:.1f}), '
                    f'{math.hypot(spot[0] - xy[0], spot[1] - xy[1]):.1f} m from the head of the stairs')

    def finish_arrive(self):
        old = self.old_floor
        self.floor_z = self.new_floor
        self.pub_floor.publish(Float32(data=float(self.floor_z)))
        self.pub_hold.publish(Bool(data=False))
        self.mode = 'IDLE'
        n = floor_number(self.levels, self.floor_z)
        self.status(f'FLOOR {n} REACHED (floor level z {self.floor_z:.1f} m, was {old:.1f} m)')
        self.set_slam_pause(False)          # running again, then cleared for the new floor
        if self.reset_slam and self.floor_z > old + 0.5:
            self.reset_2d_map()

    def set_slam_pause(self, pause):
        """slam_toolbox's pause service is a toggle: only call it when the state must change."""
        if pause == self.slam_paused:
            return
        if self.pause_cli is None or not self.pause_cli.service_is_ready():
            if pause:
                self.status('could not pause the 2D map during the climb (no pause service)',
                            warn=True)
            return
        self.pause_cli.call_async(Pause.Request())
        self.slam_paused = pause
        self.status('2D map ' + ('paused for the climb' if pause else 'running again'))

    def reset_2d_map(self):
        if self.reset_cli is None or not self.reset_cli.service_is_ready():
            self.status('2D map NOT reset automatically: run  ros2 service call '
                        '/slam_toolbox/reset slam_toolbox/srv/Reset "{}"', warn=True)
            return
        self.keep_world_before_reset()
        self.reset_cli.call_async(Reset.Request())
        self.status('new 2D map started for this floor (slam_toolbox reset)')

    # ------------------------------------------------------------------ markers
    def draw(self, path):
        arr = MarkerArray()
        line = Marker()
        line.header.frame_id = 'world'
        line.ns, line.id, line.type, line.action = 'climb_path', 0, Marker.LINE_STRIP, Marker.ADD
        line.scale.x = 0.06
        line.color.r, line.color.g, line.color.b, line.color.a = 1.0, 0.55, 0.0, 1.0
        line.pose.orientation.w = 1.0
        line.points = [Point(x=float(a), y=float(b), z=float(c)) for a, b, c in path]
        arr.markers.append(line)
        s = self.stairs_by_floor.get(min(self.floor_z, self.next_floor))
        if s:
            t = Marker()
            t.header.frame_id = 'world'
            t.ns, t.id, t.type, t.action = 'stairs_label', 0, Marker.TEXT_VIEW_FACING, Marker.ADD
            t.pose.position.x = (s['bottom'][0] + s['top'][0]) / 2
            t.pose.position.y = (s['bottom'][1] + s['top'][1]) / 2
            t.pose.position.z = self.floor_z + s['rise'] + 0.6
            t.pose.orientation.w = 1.0
            t.scale.z = 0.4
            t.color.r = t.color.g = t.color.b = t.color.a = 1.0
            t.text = f"STAIRS {s['rise']:.1f} m up"
            arr.markers.append(t)
        self.pub_markers.publish(arr)


def main():
    rclpy.init()
    node = FloorManager()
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
