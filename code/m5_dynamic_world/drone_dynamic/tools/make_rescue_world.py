#!/usr/bin/env python3
"""Write rescue_site.sdf next to building.sdf (building.sdf is not changed).
Usage: python3 make_rescue_world.py ~/PX4-Autopilot/Tools/simulation/gz/worlds/building.sdf"""
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
from drone_dynamic.rescue_world import PEOPLE, VICTIMS, make_world  # noqa: E402

src = os.path.expanduser(sys.argv[1])
dst = os.path.join(os.path.dirname(src), 'rescue_site.sdf')
with open(src, encoding='utf-8') as f:
    out = make_world(f.read())
with open(dst, 'w', encoding='utf-8') as f:
    f.write(out)
print('wrote', dst)
for v in VICTIMS:
    print('  %-9s %-15s x=%5.1f y=%5.1f' % v[:4])
for p in PEOPLE:
    print('  %-9s walking %.1f m along %s from (%.1f, %.1f) at %.1f m/s' % (p[0], p[4], p[3], p[1], p[2], p[5]))
