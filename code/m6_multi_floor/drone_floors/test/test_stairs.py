"""Offline tests: find the staircase of the two-floor world in simulated 3D-map voxels."""
import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))
from drone_floors.stairs_core import (ceiling_from_map, climb_path, find_stairs,  # noqa: E402
                                      floor_level_near, profile_from_map)
from drone_floors.two_floor_world import (F1_TOP, F2_Z, HOLE, STAIR_X0, STAIR_X1,  # noqa: E402
                                          STAIR_Y0, STAIR_Y1, boxes3d, stair_top)
from test_height import surface_voxels  # noqa: E402

PTS = surface_voxels(boxes3d())
VIS = PTS[PTS[:, 2] >= 0.1]          # /map_3d leaves out the floor itself


def test_finds_the_stairs_on_the_ground_floor():
    s = find_stairs(VIS, 0.0)
    assert s is not None
    assert abs(math.degrees(s['direction'])) < 10                 # climbs +x
    assert abs(s['bottom'][0] - STAIR_X0) < 0.5 and abs(s['top'][0] - STAIR_X1) < 0.5
    assert STAIR_Y0 - 0.2 < s['bottom'][1] < STAIR_Y1 + 0.2
    assert abs(s['next_floor_z'] - F2_Z) < 0.15
    assert 1.5 < s['width'] < 2.6


def test_rubble_and_furniture_are_not_stairs():
    rubble_only = VIS[(VIS[:, 0] < 2.0)]                           # west half: rubble, no stairs
    assert find_stairs(rubble_only, 0.0) is None


def test_no_stairs_without_an_opening_above():
    # the same steps under a closed slab must be rejected (e.g. a stepped stage in a hall)
    lid = np.array([[x, y, F1_TOP] for x in np.arange(HOLE[0], HOLE[2], 0.1)
                    for y in np.arange(HOLE[1], HOLE[3], 0.1)])
    assert find_stairs(np.vstack([VIS, lid]), 0.0) is None


def _check_path(path):
    zs = [z for _, _, z in path]
    assert all(b >= a - 1e-9 for a, b in zip(zs, zs[1:]))           # only climbs
    for x, y, z in path:
        assert z - stair_top(x) >= 1.0 - 1e-6, (x, z)               # >= 1 m over the steps
        # drone body (0.45 m) fully inside the opening whenever it is near slab height
        inside = HOLE[0] + 0.45 <= x <= HOLE[2] - 0.45 and HOLE[1] + 0.45 <= y <= HOLE[3] - 0.45
        if F1_TOP - 0.5 < z < F2_Z + 0.4:
            assert inside, (round(x, 2), round(y, 2), round(z, 2))
    assert abs(zs[-1] - (F2_Z + 1.5)) < 0.25
    assert path[-1][0] < 10.0 - 0.1 - 0.6                           # clear of the east wall


def test_climb_path_keeps_clear_of_steps_slab_and_ends_on_floor_2():
    s = find_stairs(VIS, 0.0)
    path = climb_path(s, 0.0, profile_from_map(VIS, 0.0), ceiling=ceiling_from_map(VIS, 0.0))
    assert path
    _check_path(path)


def test_climb_safe_even_if_stairs_are_found_half_a_metre_early():
    """Run 1 in Gazebo: the stairs' foot was found 0.5 m early and the drone rose under the slab."""
    s = dict(find_stairs(VIS, 0.0))
    s['bottom'] = (s['bottom'][0] - 0.5, s['bottom'][1] - 0.2)
    path = climb_path(s, 0.0, profile_from_map(VIS, 0.0), ceiling=ceiling_from_map(VIS, 0.0))
    assert path
    _check_path(path)


def test_real_floor_level_is_measured_after_the_climb():
    assert abs(floor_level_near(PTS, (6.5, 2.0), 3.0) - F2_Z) < 0.06


def test_landing_spot_on_floor_2_is_on_solid_floor_away_from_the_stairwell():
    """Run 2 in Gazebo: home on floor 2 was the head of the stairs, above the opening, and the
    final landing went down the stairwell."""
    from drone_floors.stairs_core import in_rect, safe_spot, stair_rect
    s = find_stairs(VIS, 0.0)
    head = (STAIR_X1 - 0.5, (STAIR_Y0 + STAIR_Y1) / 2)
    spot = safe_spot(PTS, F2_Z, s, head)
    assert spot is not None
    x, y = spot
    inside_hole = HOLE[0] - 0.7 < x < HOLE[2] + 0.7 and HOLE[1] - 0.7 < y < HOLE[3] + 0.7  # arms 0.35 + drift
    assert not inside_hole, spot
    assert -6.0 + 0.7 < x < 10.0 - 0.7 and 2.0 + 0.7 < y < 8.0 - 0.7, spot   # north room, clear
    assert math.hypot(x - head[0], y - head[1]) < 4.0
    # the stairwell (with the step tops) is left out of upper-floor victim search
    rect = stair_rect(s, 0.5)
    assert in_rect(np.array([[8.32, 5.48]]), rect)[0]                       # run 2 false victim
    assert not in_rect(np.array([[0.5, 6.0], [-3.5, 5.5], [4.5, -2.6]]), rect).any()


def test_pursuit_moves_smoothly_and_never_cuts_under_the_slab():
    from drone_floors.stairs_core import Pursuit
    s = find_stairs(VIS, 0.0)
    path = climb_path(s, 0.0, profile_from_map(VIS, 0.0), ceiling=ceiling_from_map(VIS, 0.0))
    pu = Pursuit(path, speed=0.3, lead=0.5)
    d = np.array(path[0], float)
    for _ in range(3000):                      # drone flies at <= 0.6 m/s towards the carrot
        c, _m, done = pu.step(tuple(d), 0.1)
        v = np.array(c) - d
        n = np.linalg.norm(v)
        d = d + (v if n < 0.06 else v / n * 0.06)
        if F1_TOP - 0.5 < d[2] < F2_Z + 0.4:   # near slab height: body inside the opening
            assert HOLE[0] + 0.35 <= d[0] <= HOLE[2] - 0.35, d
        if done:
            break
    assert done


def test_climb_found_in_the_run3_gazebo_map():
    """Run 3 in Gazebo (real 3D map near the stairs, saved here): the upper steps' fronts were
    hidden behind the lower ones and the slab was smeared ~0.8 m down, so 'no safe way up' was
    reported. The fitted stair line + median slab height find the path."""
    from drone_floors.stairs_core import best_climb_path
    for run in ('run3', 'run7'):   # run 7: fitted centre line ran along the opening's edge
        pts = np.load(os.path.join(os.path.dirname(__file__), f'{run}_stairs_map.npz'))['pts'] / 20.0
        s = find_stairs(pts, 0.0)
        assert s is not None, run
        path, _sh = best_climb_path(s, 0.0, profile_from_map(pts, 0.0, None, s),
                                    ceiling=ceiling_from_map(pts, 0.0, None, s))
        assert path, run
        zs = [z for _, _, z in path]
        assert all(b >= a - 1e-9 for a, b in zip(zs, zs[1:]))
        assert abs(zs[-1] - (s['next_floor_z'] + 1.5)) < 0.25
