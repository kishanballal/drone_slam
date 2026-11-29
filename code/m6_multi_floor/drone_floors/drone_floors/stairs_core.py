"""M6: find a staircase in the 3D map and plan a climb along it (no ROS: unit-tested offline).

What a staircase looks like to the 3D LiDAR, in 0.25 m columns:
  - 'ground top' (highest voxel that grows up from the floor without a gap) rises steadily in
    one direction, by a step-like 0.1-0.3 m per 0.25 m, up to the next floor level;
  - above those columns there is no ceiling at the usual ceiling height: a stairwell opening.
The climb follows the stairs' centre line, always `clearance` above the step under the drone,
starting 1 m before the first step and ending 1 m past the last one at floor 2 + preferred height.
"""
import math

import numpy as np


class StairParams:
    def __init__(self, **kw):
        self.cell = 0.25
        self.min_step_top = 0.12      # lower than this = floor clutter
        self.connect_gap = 0.35       # voxels must stack from the floor with gaps below this
        self.ceiling_band = (2.3, 3.6)  # above the floor: where a normal ceiling/slab is
        self.min_rise = 1.5           # stairs must climb at least this much
        self.slope = (0.35, 1.4)      # rise / run of real stairs
        self.min_cells = 12
        self.clearance = 1.2          # drone height above the step under it while climbing
        self.preferred = 1.5          # height above floor 2 at the end
        self.approach = 1.0           # start this far before the first step
        self.exit = 0.4               # end this far past the last step (walls may be close)
        self.spacing = 0.3            # waypoint spacing along the stairs
        self.body_radius = 0.75       # arms 0.35 m + margin: nothing overhead within this
        self.ceiling_clear = 0.6      # stay this far under a ceiling/slab until in the opening
        self.min_clearance = 0.8      # under a slab the step clearance may shrink to this
        for k, v in kw.items():
            if not hasattr(self, k):
                raise KeyError(k)
            setattr(self, k, v)


def _columns(pts, floor_z, p):
    """dict (i, j) -> sorted z (relative to floor) of voxels in that column."""
    rel = pts[:, 2] - floor_z
    keep = (rel > 0.05) & (rel < 7.0)
    keys = np.floor(pts[keep, :2] / p.cell).astype(np.int64)
    z = rel[keep]
    cols = {}
    for (i, j), zz in zip(map(tuple, keys), z):
        cols.setdefault((i, j), []).append(zz)
    return {k: np.sort(np.array(v)) for k, v in cols.items()}


def ground_top(zs, p):
    """Top of the stack of voxels that starts at the floor (0 if the column is bare floor)."""
    top = 0.0
    for z in zs:
        if z - top > p.connect_gap:
            break
        top = z
    return top


def find_stairs(pts, floor_z, p=None):
    """Return a dict describing the staircase, or None.

    keys: bottom (x, y), top (x, y), direction (rad), width, rise (m), next_floor_z, cells
    """
    p = p or StairParams()
    cols = _columns(pts, floor_z, p)
    cand = {}
    for k, zs in cols.items():
        top = ground_top(zs, p)
        if top < p.min_step_top:
            continue
        above = zs[(zs > top + 0.5)]
        lo, hi = p.ceiling_band
        if np.any((above > max(lo, top + 0.5)) & (above < hi)):
            continue                    # a ceiling right above: furniture or rubble, not stairs
        cand[k] = top
    # connected groups of candidate columns (8-neighbour)
    seen, best = set(), None
    for start in cand:
        if start in seen:
            continue
        group, stack = [], [start]
        seen.add(start)
        while stack:
            c = stack.pop()
            group.append(c)
            for di in (-1, 0, 1):
                for dj in (-1, 0, 1):
                    n = (c[0] + di, c[1] + dj)
                    if n in cand and n not in seen:
                        seen.add(n)
                        stack.append(n)
        if len(group) < p.min_cells:
            continue
        res = _fit(group, cand, floor_z, p)
        if res and (best is None or res['rise'] > best['rise']):
            best = res
    return best


def _fit(group, cand, floor_z, p):
    xy = (np.array(group, float) + 0.5) * p.cell
    h = np.array([cand[g] for g in group])
    if h.max() - h.min() < p.min_rise:
        return None
    # direction of steepest rise: least squares h = a*x + b*y + c
    A = np.c_[xy, np.ones(len(xy))]
    (a, b, _c), *_ = np.linalg.lstsq(A, h, rcond=None)
    slope = math.hypot(a, b)
    if not (p.slope[0] <= slope <= p.slope[1]):
        return None
    d = math.atan2(b, a)
    u = np.array([math.cos(d), math.sin(d)])
    v = np.array([-u[1], u[0]])
    s, w = xy @ u, xy @ v
    # residual check: a ramp of steps, not a random heap
    pred = h.min() + (s - s.min()) * slope
    if np.median(np.abs(pred - h)) > 0.25:
        return None
    wc = float(np.median(w))
    c0, c1 = s.min(), s.max()
    bottom = c0 * u + wc * v
    top = c1 * u + wc * v
    rise = float(h.max())
    return {'bottom': (float(bottom[0]), float(bottom[1])), 'top': (float(top[0]), float(top[1])),
            'direction': d, 'width': float(w.max() - w.min() + p.cell), 'rise': rise,
            'slope': slope, 'next_floor_z': floor_z + round(rise / 0.1) * 0.1,
            'cells': len(group)}


def climb_path(stairs, floor_z, profile, p=None, ceiling=None):
    """Waypoints (x, y, z) along the stair centre line, or None if no safe climb exists.

    profile(x, y) -> step top above floor_z under that point (from the map, or the world in tests)
    ceiling(x, y, r) -> (bottom, top) of the lowest thing overhead within r of (x, y), in map z,
                        or None if it is open above (the stairwell opening). The drone only rises
                        past a ceiling's height once its whole body is inside the opening.
    """
    p = p or StairParams()
    d = stairs['direction']
    u = (math.cos(d), math.sin(d))
    bx, by = stairs['bottom']
    tx, ty = stairs['top']
    length = math.hypot(tx - bx, ty - by)
    s_vals = np.arange(-p.approach, length + p.exit + 1e-9, p.spacing)
    nf = stairs['next_floor_z']
    end_z = nf + p.preferred
    pts, open_flags = [], []
    z_prev = floor_z + p.preferred
    for s in s_vals:
        x, y = bx + s * u[0], by + s * u[1]
        ahead = [profile(bx + (s + a) * u[0], by + (s + a) * u[1])
                 for a in (0.0, 0.3, 0.6) if s + a <= length + 0.05] or [nf - floor_z]
        z = max(z_prev, floor_z + p.preferred, floor_z + max(ahead) + p.clearance)
        c = ceiling(x, y, p.body_radius) if ceiling else None
        if c is not None and z_prev < c[1] + 0.4:      # still under the slab here
            cap = c[0] - p.ceiling_clear
            if floor_z + max(ahead) + p.min_clearance > cap + 1e-6:
                break                                   # steps too close to the slab: stop here
            z = min(z, cap)
        pts.append([x, y, z])
        open_flags.append(c is None)
        z_prev = z
    if not any(open_flags):
        return None if ceiling else [tuple(q) for q in pts]
    k = max(i for i, f in enumerate(open_flags) if f)  # last spot fully inside the opening
    if pts[k][2] < end_z:
        pts.insert(k + 1, [pts[k][0], pts[k][1], end_z])  # rise straight up there
        open_flags.insert(k + 1, True)
    for q in pts[k + 1:]:
        q[2] = max(q[2], end_z)
    return [tuple(q) for q in pts]


def stair_line(stairs, x, y, margin=0.3):
    """Step top (above the floor) at (x, y) from the fitted stairs: rise grows steadily along the
    stairs. None outside the stairs. Used where the map only shows the steps' tops (run 3 in
    Gazebo: the upper steps' fronts were hidden behind the lower ones, so they looked like a
    ceiling and no climb path was found)."""
    if not stairs:
        return None
    bx, by = stairs['bottom']
    tx, ty = stairs['top']
    L = math.hypot(tx - bx, ty - by)
    d = stairs['direction']
    a = (x - bx) * math.cos(d) + (y - by) * math.sin(d)
    b = -(x - bx) * math.sin(d) + (y - by) * math.cos(d)
    if L <= 0 or not (-margin <= a <= L + margin) or abs(b) > stairs['width'] / 2 + margin:
        return None
    return stairs['rise'] * min(1.0, max(0.0, (a + 0.3) / L))


def ceiling_from_map(pts, floor_z, p=None, stairs=None):
    """(bottom, top) of overhead structure near (x, y) from 3D-map voxels, None if open.

    Overhead = voxels between floor + 2.0 m and floor + 4.0 m that do not grow up from the floor
    (so walls and the stairs themselves do not count). With the fitted stairs given, voxels on or
    under the steps (up to 0.5 m over the stair line) are steps, not ceiling."""
    p = p or StairParams()
    cols = _columns(pts, floor_z, p)
    over = {}
    for k, zs in cols.items():
        top = ground_top(zs, p)
        line = stair_line(stairs, (k[0] + 0.5) * p.cell, (k[1] + 0.5) * p.cell)
        if line is not None:
            top = max(top, line + 0.5)
        hz = zs[(zs > top + 0.5) & (zs > 2.0) & (zs < 4.0)] if line is None else \
            zs[(zs > top) & (zs > 2.0) & (zs < 4.0)]
        if len(hz) >= 2:
            # median, not min: a slab seen at a grazing angle is smeared ~0.8 m downwards in the
            # map (run 3), which made the slab look so low that no climb path fitted under it
            over[k] = (floor_z + float(np.median(hz)), floor_z + float(hz.max()))

    def f(x, y, r):
        n = int(math.ceil(r / p.cell))
        i0, j0 = int(math.floor(x / p.cell)), int(math.floor(y / p.cell))
        best = None
        for di in range(-n, n + 1):
            for dj in range(-n, n + 1):
                c = over.get((i0 + di, j0 + dj))
                if c is None:
                    continue
                cx, cy = (i0 + di + 0.5) * p.cell, (j0 + dj + 0.5) * p.cell
                if math.hypot(cx - x, cy - y) > r + p.cell * 0.71:
                    continue
                best = c if best is None else (min(best[0], c[0]), max(best[1], c[1]))
        return best
    return f


def floor_level_near(pts, xy, guess, radius=4.0, search=0.45):
    """Real floor height near xy (most common voxel z close to the guess), or the guess."""
    d = np.hypot(pts[:, 0] - xy[0], pts[:, 1] - xy[1])
    z = pts[(d < radius) & (np.abs(pts[:, 2] - guess) < search), 2]
    if len(z) < 30:
        return guess
    vals, counts = np.unique(np.round(z, 1), return_counts=True)
    # the slab's underside (seen from below) is as dense as its top: the floor is the upper one
    return float(vals[counts >= 0.3 * counts.max()].max())


def profile_from_map(pts, floor_z, p=None, stairs=None):
    """Step height lookup built from 3D-map voxels (ground_top of each column), never lower than
    the fitted stair line when the stairs are given (steps seen only from the top)."""
    p = p or StairParams()
    cols = _columns(pts, floor_z, p)
    tops = {k: ground_top(v, p) for k, v in cols.items()}

    def f(x, y):
        i, j = int(math.floor(x / p.cell)), int(math.floor(y / p.cell))
        m = max(tops.get((i + di, j + dj), 0.0) for di in (-1, 0, 1) for dj in (-1, 0, 1))
        line = stair_line(stairs, x, y)
        return m if line is None else max(m, line)
    return f


def stair_rect(stairs, margin=0.5):
    """The stairwell as a rotated rectangle (cx, cy, direction, half_length, half_width), grown by
    margin on every side. Used to keep the stairs out of victim detection and landing spots."""
    bx, by = stairs['bottom']
    tx, ty = stairs['top']
    return ((bx + tx) / 2, (by + ty) / 2, stairs['direction'],
            math.hypot(tx - bx, ty - by) / 2 + margin, stairs['width'] / 2 + margin)


def in_rect(xy, rect):
    """Boolean mask: which of the (N, 2) points xy lie inside rect (from stair_rect)."""
    cx, cy, d, hl, hw = rect
    dx, dy = xy[:, 0] - cx, xy[:, 1] - cy
    a = dx * math.cos(d) + dy * math.sin(d)
    b = -dx * math.sin(d) + dy * math.cos(d)
    return (np.abs(a) <= hl) & (np.abs(b) <= hw)


def safe_spot(pts, floor_z, stairs, from_xy, hole_margin=1.2, wall_clear=0.75, support_r=1.0,
              min_support=0.92, radius=5.0, step=0.25):
    """Nearest point on solid floor next to the head of the stairs, to hover / land on.

    Solid floor = floor voxels (z within 0.2 m of floor_z) under at least min_support of the
    0.1 m cells within support_r. Not within hole_margin of the stairs (the stairwell opening),
    nothing standing within wall_clear, and a clear straight line from from_xy at flying height.
    Returns (x, y) or None."""
    fl = pts[np.abs(pts[:, 2] - floor_z) < 0.2]
    obst = pts[(pts[:, 2] > floor_z + 0.3) & (pts[:, 2] < floor_z + 2.2)]
    if len(fl) == 0:
        return None
    floor_cells = set(map(tuple, np.floor(fl[:, :2] / 0.1).astype(np.int64)))
    rect = stair_rect(stairs, hole_margin)
    fx, fy = from_xy
    g = np.arange(-radius, radius + 1e-9, step)
    cand = np.array([(fx + a, fy + b) for a in g for b in g if math.hypot(a, b) <= radius])
    cand = cand[~in_rect(cand, rect)]
    cand = cand[np.argsort(np.hypot(cand[:, 0] - fx, cand[:, 1] - fy))]
    n = int(math.ceil(support_r / 0.1))
    disk = [(i, j) for i in range(-n, n + 1) for j in range(-n, n + 1)
            if math.hypot(i, j) * 0.1 <= support_r]
    oxy = obst[:, :2]
    for x, y in cand:
        # a few stray voxels are map noise, a wall is many
        if len(oxy) and np.count_nonzero(np.hypot(oxy[:, 0] - x, oxy[:, 1] - y) < wall_clear) > 6:
            continue
        i0, j0 = int(math.floor(x / 0.1)), int(math.floor(y / 0.1))
        if sum((i0 + i, j0 + j) in floor_cells for i, j in disk) < min_support * len(disk):
            continue
        L = math.hypot(x - fx, y - fy)
        line = np.array([(fx + (x - fx) * t, fy + (y - fy) * t)
                         for t in np.linspace(0, 1, max(2, int(L / 0.2) + 1))])
        high = pts[(pts[:, 2] > floor_z + 1.0) & (pts[:, 2] < floor_z + 2.2), :2]
        if len(high) and any(np.count_nonzero(np.hypot(high[:, 0] - a, high[:, 1] - b) < 0.45) > 6
                             for a, b in line):
            continue
        return float(x), float(y)
    return None


class Pursuit:
    """Smooth path following: a 'carrot' slides along the 3D path at speed v and waits whenever the
    drone falls more than lead behind it. The drone always flies to the carrot, so x, y and z move
    together, with no stop at each waypoint (run 2 in Gazebo: stop-and-go looked jerky)."""

    def __init__(self, path, speed=0.3, lead=0.5):
        self.p = np.asarray(path, float)
        seg = np.linalg.norm(np.diff(self.p, axis=0), axis=1) if len(self.p) > 1 else np.zeros(0)
        self.S = np.r_[0.0, np.cumsum(seg)]
        self.speed, self.lead, self.s = speed, lead, 0.0

    @property
    def length(self):
        return float(self.S[-1])

    def at(self, s):
        s = min(max(s, 0.0), self.length)
        i = min(int(np.searchsorted(self.S, s, side='right')) - 1, len(self.p) - 2)
        if i < 0:
            return tuple(self.p[0])
        L = self.S[i + 1] - self.S[i]
        t = 0.0 if L <= 0 else (s - self.S[i]) / L
        return tuple(self.p[i] + t * (self.p[i + 1] - self.p[i]))

    def step(self, drone, dt):
        """drone = (x, y, z). Returns (carrot, moved, done)."""
        c = np.array(self.at(self.s))
        moved = False
        if np.linalg.norm(np.asarray(drone) - c) < self.lead and self.s < self.length:
            self.s = min(self.length, self.s + self.speed * dt)
            moved = True
            c = np.array(self.at(self.s))
        end = self.p[-1]
        done = (self.s >= self.length and math.hypot(drone[0] - end[0], drone[1] - end[1]) < 0.35
                and abs(drone[2] - end[2]) < 0.25)
        return tuple(c), moved, done


def best_climb_path(stairs, floor_z, profile, p=None, ceiling=None, max_shift=0.8, step=0.1):
    """climb_path along the stairs, shifted sideways (within the stairs' width) to where the
    opening above is widest. The fitted centre line can be off by ~0.6 m (run 7 in Gazebo: it ran
    along the opening's edge, the slab edge was 'overhead' all the way, and no path was found).
    Returns (path, shift) or (None, 0.0)."""
    p = p or StairParams()
    d = stairs['direction']
    nx, ny = -math.sin(d), math.cos(d)
    lim = min(max_shift, max(0.0, stairs['width'] / 2 - 0.3))
    shifts = sorted(np.arange(-lim, lim + 1e-9, step), key=abs) if lim > 0 else [0.0]
    best = None
    for sh in shifts:
        s = dict(stairs)
        s['bottom'] = (stairs['bottom'][0] + sh * nx, stairs['bottom'][1] + sh * ny)
        s['top'] = (stairs['top'][0] + sh * nx, stairs['top'][1] + sh * ny)
        path = climb_path(s, floor_z, profile, p, ceiling)
        if not path:
            continue
        n_open = sum(1 for x, y, _z in path if ceiling is None or ceiling(x, y, p.body_radius) is None)
        if best is None or n_open > best[0]:
            best = (n_open, path, float(sh))
    return (best[1], best[2]) if best else (None, 0.0)
