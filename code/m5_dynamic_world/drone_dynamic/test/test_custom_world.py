"""Offline tests for the 'run in anyone's world file' option: python3 -m pytest -q test"""
import math
import os
import sys
import xml.dom.minidom

import numpy as np

HERE = os.path.dirname(__file__)
sys.path.insert(0, os.path.join(HERE, '..'))
from drone_dynamic.custom_world import (WORLD_NAME, clearance, extract_content,  # noqa: E402
                                        make_custom_world, parse_victims, solid_boxes,
                                        spawn_warnings, victims_param)

BASE = ('﻿<?xml version="1.0"?>\n<sdf version="1.9">\n  <world name="building">\n'
        '    <physics type="ode"/>\n    <plugin name="px4_needs_this"/>\n'
        '  <model name="building"><static>true</static>\n<link name="old"/>\n</model>\n'
        '</world>\n</sdf>\n')
USER_WORLD = '''<sdf version="1.9"><world name="theirs">
  <physics type="dart"/><plugin filename="x" name="their_plugin"/><gravity>0 0 -1</gravity>
  <light type="directional" name="sun"/>
  <include><uri>https://fuel.gazebosim.org/1.0/OpenRobotics/models/Ground Plane</uri><name>ground_plane</name></include>
  <model name="hall"><static>true</static><pose>10 0 0 0 0 1.5708</pose>
    <link name="w"><pose>2 0 1 0 0 0</pose>
      <collision name="c"><geometry><box><size>4 0.2 2</size></box></geometry></collision></link></model>
  <include><uri>model://their_chair</uri><pose>1 1 0 0 0 0</pose></include>
  <actor name="walker"/>
</world></sdf>'''
MODEL_ONLY = '<sdf version="1.9"><model name="house"><static>true</static><link name="l"/></model></sdf>'
SAMPLE = os.path.join(HERE, '..', '..', 'custom_worlds', 'sample_office.sdf')


def test_their_settings_replaced_and_content_kept():
    out, notes = make_custom_world(BASE, USER_WORLD, parse_victims('1,2,lying/3,4,sitting'))
    doc = xml.dom.minidom.parseString(out.lstrip('﻿').encode())
    assert doc.getElementsByTagName('world')[0].getAttribute('name') == WORLD_NAME
    assert 'px4_needs_this' in out and 'their_plugin' not in out          # our plugins only
    assert 'dart' not in out and '0 0 -1' not in out and 'Ground Plane' not in out
    assert 'name="old"' not in out and 'name="hall"' in out and '<actor name="walker"' in out
    assert 'victim_lying' in out and 'victim_sitting' in out
    text = ' '.join(notes)
    assert 'their_chair' in text and 'actor' in text and 'physics' in text


def test_model_only_file_becomes_the_building():
    content, notes = extract_content(MODEL_ONLY)
    assert len(content) == 1 and 'house' in content[0] and 'model file' in notes[0]


def test_victims_parse_and_ground_truth_relative_to_spawn():
    v = parse_victims(' 5,6,Lying ; 7.5,-1,sitting/')
    assert v == [(5.0, 6.0, 'lying'), (7.5, -1.0, 'sitting')]
    assert victims_param(v, (4.0, 4.0)) == [1.0, 2.0, 3.5, -5.0]
    assert victims_param([]) == [0.0]


def test_box_footprint_uses_model_link_and_yaw():
    (cx, cy, yaw, sx, sy, sz, top, name), = solid_boxes(USER_WORLD)
    assert name == 'hall' and abs(cx - 10) < 1e-3 and abs(cy - 2) < 1e-3 and top == 2.0
    assert clearance(solid_boxes(USER_WORLD), 10, 2) == 0.0              # inside the wall
    assert abs(clearance(solid_boxes(USER_WORLD), 11.1, 2) - 1.0) < 1e-3  # wall is 0.2 thick, turned
    assert spawn_warnings(USER_WORLD, (10.0, 1.0)) and not spawn_warnings(USER_WORLD, (0.0, 0.0))


def _sample():
    with open(SAMPLE, encoding='utf-8') as f:
        return f.read()


SAMPLE_SPAWN = (4.0, 4.0)
SAMPLE_VICTIMS = parse_victims('17,6.5,lying/11,1.5,sitting/2,16.3,lying/5.8,14.5,sitting')


def test_sample_office_converts_cleanly():
    out, _ = make_custom_world(BASE, _sample(), SAMPLE_VICTIMS)
    xml.dom.minidom.parseString(out.lstrip('﻿').encode())
    assert 'gz-sim-physics-system' not in out and 'name="ground_plane"' not in out
    assert spawn_warnings(_sample(), SAMPLE_SPAWN, SAMPLE_VICTIMS) == []


def test_sample_office_every_victim_reachable_at_flight_height():
    """Rasterise what the 2D LiDAR sees (boxes taller than 1.5 m, inflated by the drone's
    0.45 m radius) and flood-fill from the start spot."""
    res, ox, oy = 0.1, -1.0, -1.0
    W, H = 230, 210
    tall = [b for b in solid_boxes(_sample()) if b[6] > 1.5]
    ys, xs = np.mgrid[0:H, 0:W]
    px, py = ox + (xs + 0.5) * res, oy + (ys + 0.5) * res
    occ = np.zeros((H, W), bool)
    for cx, cy, yaw, sx, sy, *_ in tall:
        c, s = math.cos(yaw), math.sin(yaw)
        lx, ly = c * (px - cx) + s * (py - cy), -s * (px - cx) + c * (py - cy)
        d = np.hypot(np.maximum(abs(lx) - sx / 2, 0), np.maximum(abs(ly) - sy / 2, 0))
        occ |= d < 0.45
    seen = np.zeros_like(occ)
    stack = [(int((SAMPLE_SPAWN[1] - oy) / res), int((SAMPLE_SPAWN[0] - ox) / res))]
    while stack:
        r, c = stack.pop()
        if 0 <= r < H and 0 <= c < W and not occ[r, c] and not seen[r, c]:
            seen[r, c] = True
            stack += [(r + 1, c), (r - 1, c), (r, c + 1), (r, c - 1)]
    for x, y, _ in SAMPLE_VICTIMS:
        r, c = int((y - oy) / res), int((x - ox) / res)
        assert seen[r - 8:r + 9, c - 8:c + 9].any(), (x, y)          # within 0.8 m of a victim
    assert seen.sum() * res * res > 140                               # most of the 240 m2 floor
