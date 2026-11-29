"""Offline tests for the M6 height planner, on voxels sampled from the two-floor world."""
import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))
from drone_floors.height_core import HeightParams, RateLimiter, choose_height  # noqa: E402
from drone_floors.two_floor_world import F2_Z, boxes3d  # noqa: E402


def surface_voxels(boxes, step=0.1):
    """What the 3D LiDAR could see of each box: its top, its bottom and its sides, as 0.1 m voxels."""
    out = []
    for x0, y0, z0, x1, y1, z1 in boxes:
        xs = np.arange(x0, x1 + 1e-9, step)
        ys = np.arange(y0, y1 + 1e-9, step)
        zs = np.arange(z0, z1 + 1e-9, step)
        X, Y = np.meshgrid(xs, ys)
        for z in (z0, z1):
            out.append(np.c_[X.ravel(), Y.ravel(), np.full(X.size, z)])
        for x in (x0, x1):
            Yz, Z = np.meshgrid(ys, zs)
            out.append(np.c_[np.full(Yz.size, x), Yz.ravel(), Z.ravel()])
        for y in (y0, y1):
            Xz, Z = np.meshgrid(xs, zs)
            out.append(np.c_[Xz.ravel(), np.full(Xz.size, y), Z.ravel()])
    pts = np.vstack(out)
    return np.unique(np.round(pts / step) * step, axis=0)


PTS = surface_voxels(boxes3d())


def test_open_room_flies_at_preferred():
    z, info = choose_height(PTS, (-2.0, -1.0), 0.0, 0.0, 1.5)
    assert abs(z - 1.5) < 1e-6 and not info['blocked'], info


def test_goes_lower_before_dropped_ceiling():
    # SE room, heading +x towards the dropped ceiling (starts at x = 4.1, bottom 1.9 m)
    z, info = choose_height(PTS, (2.9, -2.0), 0.0, 0.0, 1.5)
    assert z <= 1.9 - 0.6 + 1e-6 and z >= 0.8 and 'lower' in info['reason'], info


def test_goes_higher_over_rubble():
    z, info = choose_height(PTS, (-3.0, 3.6), math.pi / 2, 0.0, 1.5)     # walking into the rubble
    assert z >= 1.1 + 0.6 - 1e-6 and 'higher' in info['reason'], info
    assert z <= 3.0 - 0.6 + 1e-6                                          # still under the slab


def test_walls_next_to_the_drone_are_ignored():
    z, info = choose_height(PTS, (-5.5, -1.0), math.pi, 0.0, 1.5)        # 0.5 m from the west wall
    assert abs(z - 1.5) < 1e-6 and info['walls'] > 0, info


def test_first_floor_uses_its_own_floor():
    z, info = choose_height(PTS, (-3.0, -1.0), 0.0, F2_Z, F2_Z + 1.5)
    assert abs(z - (F2_Z + 1.5)) < 1e-6, info


def test_too_small_gap_is_blocked():
    pts = np.array([[0.0, 0.0, z] for z in (0.5, 0.55, 0.6, 1.6, 1.65, 1.7)])   # 1.0 m gap
    z, info = choose_height(pts, (0.0, 0.0), 0.0, 0.0, 1.1, HeightParams(min_gap=0.5))
    assert info['blocked'] and abs(z - 1.1) < 1e-6          # holds its height


def test_rate_limiter_is_smooth():
    r = RateLimiter(rate=0.4, start=1.5)
    vals = [r.step(1.2, 0.2) for _ in range(5)]
    assert abs(vals[0] - 1.42) < 1e-9 and abs(vals[-1] - 1.2) < 1e-9


def test_single_stray_voxel_is_ignored():
    pts = np.vstack([PTS, [[-2.0, -1.0, 1.05]]])                          # one noise voxel overhead
    z, info = choose_height(pts, (-2.0, -1.0), 0.0, 0.0, 1.5)
    assert abs(z - 1.5) < 1e-6, info
