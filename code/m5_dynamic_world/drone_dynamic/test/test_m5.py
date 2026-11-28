"""Offline tests for M5 (no ROS, no Gazebo): python3 -m pytest -q test"""
import math
import os
import sys
import xml.dom.minidom

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))
from drone_dynamic.filter_core import clear_around, quat_to_rot, remove_near_people  # noqa: E402
from drone_dynamic.rescue_world import FURNITURE, PEOPLE, VICTIMS, boxes, make_world  # noqa: E402

BASE = ('﻿<?xml version="1.0"?>\n<sdf version="1.9">\n  <world name="building">\n'
        '    <physics type="ode"/>\n  <model name="building"><static>true</static>\n'
        '<link name="old"/>\n</model>\n</world>\n</sdf>\n')


def dist_box(x, y, b):
    return math.hypot(max(b[0] - x, 0, x - b[2]), max(b[1] - y, 0, y - b[3]))


def walk_points(p, n=40):
    _, x, y, ax, L, _ = p
    return [(x + s, y) if ax == 'x' else (x, y + s) for s in np.linspace(0, L, n)]


def test_world_is_valid_xml_with_new_name_and_victims():
    out = make_world(BASE)
    doc = xml.dom.minidom.parseString(out.encode())
    assert doc.getElementsByTagName('world')[0].getAttribute('name') == 'rescue_site'
    assert 'name="old"' not in out and 'rescue_building' in out
    assert out.count('<include>') == len(VICTIMS)


def test_victims_clear_of_walls_and_furniture():
    for _, _, x, y, _ in VICTIMS:
        assert min(dist_box(x, y, b) for b in boxes()) >= 1.0


def test_people_paths_clear_and_away_from_victims_and_start():
    for p in PEOPLE:
        pts = walk_points(p)
        assert min(dist_box(x, y, b) for x, y in pts for b in boxes()) >= 0.6   # radius 0.25 + margin
        assert min(math.hypot(x - vx, y - vy) for x, y in pts for _, _, vx, vy, _ in VICTIMS) >= 1.5
        assert min(math.hypot(x, y) for x, y in pts) >= 2.0                      # drone takes off at 0,0


def test_low_furniture_under_flight_height():
    for name, *_rest in FURNITURE:
        sz = _rest[4]
        assert sz <= 1.0 or sz >= 1.8, name     # nothing at the drone's 1.5 m height except walls


def test_every_victim_reachable_through_doors():
    """Rasterise the tall boxes (what the 2D LiDAR sees) and flood-fill from the start."""
    res, ox, oy = 0.1, -12.2, -9.2
    W, H = 244, 184
    occ = np.zeros((H, W), bool)
    for b in boxes():
        if b[4] < 1.76:
            continue
        c0, c1 = int((b[0] - ox) / res), int(math.ceil((b[2] - ox) / res))
        r0, r1 = int((b[1] - oy) / res), int(math.ceil((b[3] - oy) / res))
        occ[max(r0, 0):r1, max(c0, 0):c1] = True
    # inflate by the drone half-width + margin (0.5 m) so 1.8 m doors must really be open
    k = 5
    infl = occ.copy()
    for dr in range(-k, k + 1):
        for dc in range(-k, k + 1):
            if dr * dr + dc * dc <= k * k:
                infl |= np.roll(np.roll(occ, dr, 0), dc, 1)
    seen = np.zeros_like(infl)
    start = (int((0 - oy) / res), int((0 - ox) / res))
    stack = [start]
    seen[start] = True
    while stack:
        r, c = stack.pop()
        for dr, dc in ((1, 0), (-1, 0), (0, 1), (0, -1)):
            y, x = r + dr, c + dc
            if 0 <= y < H and 0 <= x < W and not infl[y, x] and not seen[y, x]:
                seen[y, x] = True
                stack.append((y, x))
    for name, _, x, y, _ in VICTIMS:
        assert seen[int((y - oy) / res), int((x - ox) / res)], name


def test_filter_removes_person_any_tilt():
    rng = np.random.default_rng(0)
    person = (3.0, 1.0)
    near = np.c_[3.0 + rng.uniform(-0.3, 0.3, 50), 1.0 + rng.uniform(-0.3, 0.3, 50), rng.uniform(0, 2, 50)]
    far = np.c_[rng.uniform(-5, 0, 50), rng.uniform(-5, 5, 50), rng.uniform(0, 2, 50)]
    pts_map = np.vstack([near, far])
    for roll in (0.0, 0.1):
        c, s = math.cos(roll / 2), math.sin(roll / 2)
        R_sm = quat_to_rot(s, 0, 0, c)                  # sensor -> map rotation
        t_sm = np.array([0.5, -0.2, 1.5])
        pts_s = (pts_map - t_sm) @ R_sm                 # map -> sensor
        R_ms, t_ms = R_sm.T, -R_sm.T @ t_sm
        kept, n = remove_near_people(pts_s, [person], R_ms, t_ms, 0.7)
        assert n == 50 and len(kept) == 50


def test_filter_passthrough_without_people():
    pts = np.ones((10, 3))
    kept, n = remove_near_people(pts, [], np.eye(3), np.zeros(3))
    assert n == 0 and len(kept) == 10


def test_people_yaml_axes_quoted_and_match_world():
    import re
    txt = open(os.path.join(os.path.dirname(__file__), '..', 'config', 'people.yaml')).read()
    m = re.search(r"axes:\s*\[([^\]]*)\]", txt)
    axes = [a.strip() for a in m.group(1).split(',')]
    assert all(a[0] == a[-1] == "'" for a in axes)          # quoted, so 'y' stays a string
    assert [a.strip("'") for a in axes] == [p[3] for p in PEOPLE]


def test_edge_safe_map_blocks_border_and_unknown():
    import pytest
    pytest.importorskip('rclpy')
    pytest.importorskip('drone_planning.dynamic_tracker')   # runs in WSL after the build
    from drone_dynamic.people_tracker import EdgeSafeStaticMap
    g = np.zeros((40, 40), int)
    g[:, 30:] = -1                                    # unknown strip on the right
    m = EdgeSafeStaticMap(g, 0.1, 0.0, 0.0, wall_margin=0.5)
    assert m.is_dynamic_candidate(1.5, 2.0)           # open floor
    assert not m.is_dynamic_candidate(0.2, 2.0)       # map border
    assert not m.is_dynamic_candidate(2.7, 2.0)       # next to unknown


def test_standing_person_cleared_from_map_copy_walls_kept():
    g = np.zeros((60, 60), int)
    g[29:32, 29:32] = 100                 # person-sized blob at (3.0, 3.0), 0.1 m cells
    g[0, :] = 100                         # a wall far away
    out = clear_around(g, 0.1, 0.0, 0.0, [(3.05, 3.05)], 0.45)
    assert out[29:32, 29:32].max() == 0
    assert out[0, :].min() == 100
    assert g[30, 30] == 100               # input untouched
