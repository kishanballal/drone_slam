#!/usr/bin/env python3
"""Write two_floor_site.sdf next to building.sdf (building.sdf itself is only read).

  python3 make_two_floor_world.py ~/PX4-Autopilot/Tools/simulation/gz/worlds/building.sdf
"""
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
from drone_floors.two_floor_world import VICTIMS, make_world  # noqa: E402

base = os.path.expanduser(sys.argv[1])
with open(base, encoding='utf-8') as f:
    sdf = make_world(f.read())
out = os.path.join(os.path.dirname(base), 'two_floor_site.sdf')
with open(out, 'w', encoding='utf-8') as f:
    f.write(sdf)
print(f'wrote {out}: 2 floors + stairs, {len(VICTIMS)} victims (3 per floor)')
