"""M6: choose the flight height from the 3D map (no ROS here, so it is unit-tested offline).

Idea: look at the 3D-map voxels in a short 'tube' around the drone and ahead of it. Each 0.2 m
column of the tube is one of
  - empty                      -> no limit
  - an obstacle from the floor (rubble, table, victim): its top is a LOWER limit
  - something hanging from above (dropped ceiling, beam, duct, the slab): its bottom is an UPPER limit
  - a wall (no free gap the drone fits in) -> ignored: the 2D planner already keeps away from walls
The drone flies at  floor + preferred  unless that breaks a limit; then it moves up or down to the
middle of what is allowed. If the free gap is smaller than the drone needs, it reports 'blocked'.
"""
import math

import numpy as np


class HeightParams:
    def __init__(self, **kw):
        self.preferred = 1.5      # m above the floor in open rooms
        self.min_alt = 0.8        # never lower than this above the floor
        self.max_alt = 2.6        # never higher than this above the floor (the room ceiling may be unseen)
        self.clear_below = 0.6    # m between the drone and anything under it
        self.clear_above = 0.6    # m between the drone and anything over it
        self.min_gap = 0.9        # a column needs a free gap this tall or it counts as wall
        self.cell = 0.2           # column size
        self.radius = 0.7         # tube radius around the drone (arms 0.35 m + margin)
        self.ahead = (0.0, 0.5, 1.0)  # tube centres along the direction of travel (m)
        self.min_support = 3        # a surface needs this many voxels within 0.11 m height in its column
        self.floor_band = 0.15    # voxels this close to the floor are the floor itself
        for k, v in kw.items():
            if not hasattr(self, k):
                raise KeyError(k)
            setattr(self, k, v)


def tube_mask(pts, xy, heading, p):
    """Voxels whose x, y are within p.radius of the drone or of points ahead along the heading."""
    m = np.zeros(len(pts), bool)
    c, s = math.cos(heading), math.sin(heading)
    for a in p.ahead:
        cx, cy = xy[0] + a * c, xy[1] + a * s
        m |= np.hypot(pts[:, 0] - cx, pts[:, 1] - cy) <= p.radius
    return m


def solid(zs, min_support):
    """Drop stray voxels: keep a z only if the column has a surface or a run there
    (>= min_support voxels within 0.11 m of it, itself included)."""
    zs = np.sort(zs)
    if len(zs) == 0 or min_support <= 1:
        return zs
    lo = np.searchsorted(zs, zs - 0.11, 'left')
    hi = np.searchsorted(zs, zs + 0.11, 'right')
    return zs[(hi - lo) >= min_support]


def column_gaps(zs, lo, hi, min_gap):
    """Free vertical gaps [(bottom, top), ...] in one column between lo and hi, given occupied z's."""
    zs = np.sort(zs[(zs > lo) & (zs < hi)])
    edges = np.concatenate(([lo], zs, [hi]))
    gaps = []
    for a, b in zip(edges[:-1], edges[1:]):
        if b - a >= min_gap:
            gaps.append((float(a), float(b)))
    return gaps


def choose_height(pts, xy, heading, floor_z, current_alt, p=None):
    """Return (target altitude in map z, info dict).

    pts: (N, 3) 3D-map voxels (map frame). floor_z: floor of the storey the drone is on.
    current_alt: drone z now (map frame), used to pick the gap the drone is already in.
    """
    p = p or HeightParams()
    lo_world = floor_z + p.floor_band
    hi_world = floor_z + p.max_alt + p.clear_above        # what is above that does not matter
    pref = floor_z + p.preferred
    low, high = floor_z + p.min_alt, floor_z + p.max_alt
    why_low, why_high = '', ''
    walls = 0
    if len(pts):
        sel = pts[tube_mask(pts, xy, heading, p)]
        sel = sel[(sel[:, 2] > lo_world) & (sel[:, 2] < hi_world + 1.0)]
    else:
        sel = np.zeros((0, 3))
    if len(sel):
        keys = np.floor(sel[:, :2] / p.cell).astype(np.int64)
        order = np.lexsort((keys[:, 1], keys[:, 0]))
        keys, sel = keys[order], sel[order]
        split = np.flatnonzero(np.any(np.diff(keys, axis=0) != 0, axis=1)) + 1
        for col in np.split(sel[:, 2], split):
            col = solid(col, p.min_support)
            if len(col) == 0:
                continue
            gaps = column_gaps(col, floor_z, hi_world, p.min_gap)
            if not gaps:
                walls += 1
                continue
            # the gap the drone is in now (or the nearest one)
            g = min(gaps, key=lambda ab: 0.0 if ab[0] <= current_alt <= ab[1]
                    else min(abs(current_alt - ab[0]), abs(current_alt - ab[1])))
            if g[0] > floor_z + 1e-6 and g[0] + p.clear_below > low:
                low, why_low = g[0] + p.clear_below, f'obstacle {g[0] - floor_z:.2f} m high below'
            if g[1] < hi_world - 1e-6 and g[1] - p.clear_above < high:
                high, why_high = g[1] - p.clear_above, f'ceiling {g[1] - floor_z:.2f} m above'
    if low <= high:
        target = min(max(pref, low), high)
        blocked = False
    else:   # squeezed (usually a doorway edge, the stairs or a wall seen at an angle): hold height
        target = min(max(current_alt, floor_z + p.min_alt), floor_z + p.max_alt)
        blocked = True
    reason = 'open space'
    if target > pref + 0.05:
        reason = 'fly higher: ' + why_low
    elif target < pref - 0.05:
        reason = 'fly lower: ' + why_high
    if blocked:
        reason = 'SQUEEZED, holding height: ' + ', '.join(r for r in (why_low, why_high) if r)
    return target, {'low': low, 'high': high, 'blocked': blocked, 'reason': reason, 'walls': walls}


class RateLimiter:
    """Change the commanded altitude smoothly (m/s), so the drone does not jump."""

    def __init__(self, rate=0.4, start=None):
        self.rate, self.value = rate, start

    def step(self, target, dt):
        if self.value is None:
            self.value = target
        d = max(-self.rate * dt, min(self.rate * dt, target - self.value))
        self.value += d
        return self.value
