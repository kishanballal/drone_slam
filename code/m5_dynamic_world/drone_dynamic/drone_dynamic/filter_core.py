"""Pure-numpy helpers for the people filter (unit-tested without ROS)."""
import math

import numpy as np


def quat_to_rot(x, y, z, w):
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def remove_near_people(pts, people_map, R, t, radius=0.7):
    """Drop cloud points within `radius` of any walking person.

    pts        (N, 3) points in the sensor frame
    people_map list of (x, y) in the map frame (people are vertical lines there)
    R, t       rotation + translation that take MAP points into the SENSOR frame
    Returns (kept_pts, n_removed). Works for any sensor tilt: each person is a vertical
    line in the map, turned into a line in the sensor frame, and we measure the
    distance from every point to that line."""
    if len(pts) == 0 or not people_map:
        return pts, 0
    keep = np.ones(len(pts), bool)
    d = R @ np.array([0.0, 0.0, 1.0])            # map 'up' in the sensor frame
    for px, py in people_map:
        p0 = R @ np.array([px, py, 0.0]) + t
        v = pts - p0
        along = v @ d
        perp = v - np.outer(along, d)
        keep &= (perp ** 2).sum(axis=1) > radius * radius
    return pts[keep], int((~keep).sum())


def clear_around(grid, res, ox, oy, points, radius):
    """Copy of grid with cells within radius of any (x, y) set to free (0)."""
    g = np.array(grid, dtype=np.int16, copy=True)
    h, w = g.shape
    r = int(math.ceil(radius / res))
    yy, xx = np.mgrid[-r:r + 1, -r:r + 1]
    disk = (xx * xx + yy * yy) <= r * r
    for x, y in points:
        c, rr = int((x - ox) / res), int((y - oy) / res)
        r0, r1, c0, c1 = rr - r, rr + r + 1, c - r, c + r + 1
        if r1 <= 0 or c1 <= 0 or r0 >= h or c0 >= w:
            continue
        sub = g[max(r0, 0):min(r1, h), max(c0, 0):min(c1, w)]
        d = disk[max(r0, 0) - r0:max(r0, 0) - r0 + sub.shape[0],
                 max(c0, 0) - c0:max(c0, 0) - c0 + sub.shape[1]]
        sub[d & (sub > 0)] = 0
    return g
