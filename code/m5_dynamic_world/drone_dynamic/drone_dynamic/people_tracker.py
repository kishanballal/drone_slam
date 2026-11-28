"""M5 people tracker = the M2c dynamic_tracker with one fix for mapping-while-tracking.

M2c froze a finished map. In M5 the map is still growing, and the first M5 run (Nov 28) showed
false 'people' on the outer walls: wall hits that land in the map's last row/column or next to
still-unknown cells looked like objects on free floor. Here unknown cells and the map border
count like walls (nothing within wall_margin of them is reported).

Run 2 (Nov 28) showed the second problem: a person who stood still (end of their walk, or
waiting for the drone) was copied into the 2D map at the next map refresh, then counted as
'static', lost by the tracker, and so no longer cut out of the 3D map -> orange ghost columns.
Fix: before each refresh, cells within keep_radius of a person we are tracking are cleared in
the map copy, so a standing person stays a person. M2c's code is not changed.
"""
import math

import numpy as np
import rclpy

import drone_planning.dynamic_tracker as dt
from drone_dynamic.filter_core import clear_around
from drone_planning.tracker_core import StaticMap, dilate


class EdgeSafeStaticMap(StaticMap):
    def __init__(self, grid, res, ox, oy, wall_margin=0.35, occ_thresh=65):
        super().__init__(grid, res, ox, oy, wall_margin, occ_thresh)
        g = np.asarray(grid, dtype=np.int16)
        r = max(1, int(math.ceil(wall_margin / self.res)))
        blocked = (g >= occ_thresh) | (g < 0)
        blocked[:r, :] = blocked[-r:, :] = True
        blocked[:, :r] = blocked[:, -r:] = True
        self.near_wall = dilate(blocked, r)


dt.StaticMap = EdgeSafeStaticMap      # dynamic_tracker builds its map copy with this name


class PeopleTracker(dt.DynamicTracker):
    def __init__(self):
        super().__init__()
        self.keep_radius = float(self.declare_parameter('keep_radius', 0.45).value)

    def on_map(self, msg):
        t = self.now_s()
        if self.static is not None and (self.refreeze <= 0 or t - self.frozen_at < self.refreeze):
            return
        i = msg.info
        grid = np.asarray(msg.data, dtype=np.int16).reshape(i.height, i.width)
        people = [(tr['x'], tr['y']) for tr in self.tracker.confirmed().values()]
        if people:
            grid = clear_around(grid, i.resolution, i.origin.position.x, i.origin.position.y,
                                people, self.keep_radius)
        self.static = EdgeSafeStaticMap(grid, i.resolution, i.origin.position.x,
                                        i.origin.position.y, wall_margin=self.wall_margin)
        if self.frozen_at is None:
            self.get_logger().info('map copy ready; refreshed every %.0f s, tracked people kept '
                                   'out of it' % self.refreeze)
        self.frozen_at = t


def main():
    rclpy.init()
    node = PeopleTracker()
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
