"""Offline checks of the two-floor world (no ROS, no Gazebo)."""
import math
import os
import re
import sys
import xml.dom.minidom

import numpy as np

HERE = os.path.dirname(__file__)
sys.path.insert(0, os.path.join(HERE, '..'))
from drone_floors.two_floor_world import (F1_TOP, F2_Z, HOLE, RISE, STAIR_X1, STEPS,  # noqa: E402
                                          VICTIMS, boxes3d, make_world)

BASE = ('<?xml version="1.0"?>\n<sdf version="1.9">\n  <world name="building">\n'
        '    <physics type="ode"/>\n  <model name="building"><static>true</static>\n'
        '<link name="old"/>\n</model>\n</world>\n</sdf>\n')


def test_world_xml_valid_with_victims():
    out = make_world(BASE)
    doc = xml.dom.minidom.parseString(out.encode())
    assert doc.getElementsByTagName('world')[0].getAttribute('name') == 'two_floor_site'
    assert out.count('<include>') == len(VICTIMS) and 'name="old"' not in out


def test_stairs_reach_the_first_floor():
    assert abs(STEPS * RISE - F2_Z) < 1e-9
    assert HOLE[0] < STAIR_X1 <= HOLE[2]


def _footprints(zlo, zhi):
    """2D boxes of everything that blocks the drone between heights zlo and zhi."""
    return [(x0, y0, x1, y1) for x0, y0, z0, x1, y1, z1 in boxes3d() if z0 < zhi and z1 > zlo]


def _dist(x, y, b):
    return math.hypot(max(b[0] - x, 0, x - b[2]), max(b[1] - y, 0, y - b[3]))


def test_victims_clear_and_floors_apart():
    for _n, _m, x, y, z, _ in VICTIMS:
        walls = _footprints(z + 0.3, z + 1.0)          # what stands next to it at its height
        assert min(_dist(x, y, b) for b in walls) >= 0.9, (x, y)
    f1 = [(x, y) for _n, _m, x, y, z, _ in VICTIMS if z == 0]
    f2 = [(x, y) for _n, _m, x, y, z, _ in VICTIMS if z > 0]
    assert len(f1) == 3 and len(f2) == 3
    assert min(math.dist(a, b) for a in f1 for b in f2) >= 2.0   # one pin per victim, never merged


def test_params_ground_truth_matches_world():
    txt = open(os.path.join(HERE, '..', 'config', 'm6_params.yaml')).read()
    gt = [float(v) for v in re.search(r'ground_truth_xy:\s*\[([^\]]*)\]', txt).group(1).split(',')]
    assert gt == [v for _n, _m, x, y, _z, _ in VICTIMS for v in (x, y)]


def _reach(start, zlo, zhi, targets, radius=0.45):
    res, ox, oy, W, H = 0.1, -6.5, -4.5, 170, 130
    ys, xs = np.mgrid[0:H, 0:W]
    px, py = ox + (xs + 0.5) * res, oy + (ys + 0.5) * res
    occ = np.zeros((H, W), bool)
    for x0, y0, x1, y1 in _footprints(zlo, zhi):
        d = np.hypot(np.maximum(np.maximum(x0 - px, px - x1), 0), np.maximum(np.maximum(y0 - py, py - y1), 0))
        occ |= d < radius
    seen = np.zeros_like(occ)
    stack = [(int((start[1] - oy) / res), int((start[0] - ox) / res))]
    while stack:
        r, c = stack.pop()
        if 0 <= r < H and 0 <= c < W and not occ[r, c] and not seen[r, c]:
            seen[r, c] = True
            stack += [(r + 1, c), (r - 1, c), (r, c + 1), (r, c - 1)]
    for x, y in targets:
        r, c = int((y - oy) / res), int((x - ox) / res)
        assert seen[r - 8:r + 9, c - 8:c + 9].any(), (x, y)


def test_ground_floor_reachable_at_1_2_m():
    """1.2 m: the height under the dropped ceiling; the rubble (1.1 m) is flown over higher."""
    f1 = [(x, y) for _n, _m, x, y, z, _ in VICTIMS if z == 0] + [(4.0, 5.5)]   # + foot of stairs
    _reach((0.0, 0.0), 1.0, 1.4, f1)


def test_first_floor_reachable_from_the_stairs():
    f2 = [(x, y) for _n, _m, x, y, z, _ in VICTIMS if z > 0]
    _reach((9.0, 5.5), F2_Z + 1.2, F2_Z + 1.8, f2)                  # end of the climb
    assert F1_TOP < F2_Z
