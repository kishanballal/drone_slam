"""M6 world: 'two_floor_site', a 2-storey building with a staircase between the floors.

16 x 12 m, ground floor z 0-3.0, concrete slab z 3.0-3.2, first floor z 3.2-6.2, roof on top.
The stairs (16 steps x 0.2 m rise x 0.25 m run, 2 m wide) climb +x in the north hall under a
5 x 3.5 m stairwell opening in the slab. All doors 1.8 m. Two 'conditions' make the drone change
height on the ground floor: a dropped ceiling (bottom at 1.9 m) over the SE room -> fly lower,
and a 1.1 m rubble pile in the north hall -> fly higher over it.

  GROUND FLOOR (z 0-3)                           FIRST FLOOR (z 3.2-6.2)
  y=8 +----------------------------------+      +----------------+-----------------+
      |  rubble    north hall  [stairs>] |      |  NW room       D   NE room [hole]|
      |  (1.1 m)           (opening above)      |  victim        |                 |
  y=2 +----D---------------------D-------+      +-------D--------+--------D--------+
      |  SW room  drone  |  SE room       |      |  SW room       |  SE room        |
      |  (0,0)    D      |  low ceiling   |      |  victim        D  victim         |
  y=-4+------------------+----------------+      +----------------+-----------------+
     x=-6               x=2              x=10
"""
import re

T = 0.2                    # wall thickness
F1_TOP = 3.0               # ground-floor ceiling = slab bottom
SLAB = 0.2
F2_Z = F1_TOP + SLAB       # first-floor level (3.2)
F2_H = 3.0
ROOF_Z = F2_Z + F2_H       # 6.2
X0, X1, Y0, Y1 = -6.0, 10.0, -4.0, 8.0

STEPS = 16
RISE = F2_Z / STEPS        # 0.2
RUN = 0.25
STAIR_X0, STAIR_Y0, STAIR_Y1 = 4.6, 4.5, 6.5          # first step starts at x = 4.6
STAIR_X1 = STAIR_X0 + STEPS * RUN                     # 8.6, top step reaches the slab edge
HOLE = (4.0, 4.0, 9.0, 7.5)                           # stairwell opening in the slab (x0,y0,x1,y1)

WALL_RGB = (0.82, 0.82, 0.80)
SLAB_RGB = (0.6, 0.6, 0.62)
STAIR_RGB = (0.55, 0.45, 0.35)


def _hwall(name, y, xa, xb, z0, h, doors=()):
    """wall along x at y from xa to xb, door gaps [(a, b)] -> boxes."""
    cuts = [xa] + [v for d in sorted(doors) for v in d] + [xb]
    out = []
    for i in range(0, len(cuts), 2):
        a, b = cuts[i], cuts[i + 1]
        if b - a > 1e-6:
            out.append((f'{name}_{i // 2}', (a + b) / 2, y, z0, b - a + T, T, h, WALL_RGB))
    return out


def _vwall(name, x, ya, yb, z0, h, doors=()):
    cuts = [ya] + [v for d in sorted(doors) for v in d] + [yb]
    out = []
    for i in range(0, len(cuts), 2):
        a, b = cuts[i], cuts[i + 1]
        if b - a > 1e-6:
            out.append((f'{name}_{i // 2}', x, (a + b) / 2, z0, T, b - a + T, h, WALL_RGB))
    return out


def _slab(name, z0, h, hole=None, rgb=SLAB_RGB):
    if hole is None:
        return [(name, (X0 + X1) / 2, (Y0 + Y1) / 2, z0, X1 - X0, Y1 - Y0, h, rgb)]
    hx0, hy0, hx1, hy1 = hole
    parts = [(X0, Y0, X1, hy0), (X0, hy1, X1, Y1), (X0, hy0, hx0, hy1), (hx1, hy0, X1, hy1)]
    return [(f'{name}_{i}', (a + c) / 2, (b + d) / 2, z0, c - a, d - b, h, rgb)
            for i, (a, b, c, d) in enumerate(parts) if c - a > 1e-6 and d - b > 1e-6]


def _stairs():
    """Solid steps: step i covers x from its front edge to the top, so nothing hangs in the air."""
    out = []
    for i in range(STEPS):
        xa = STAIR_X0 + i * RUN
        out.append((f'step_{i + 1:02d}', (xa + STAIR_X1) / 2, (STAIR_Y0 + STAIR_Y1) / 2, i * RISE,
                    STAIR_X1 - xa, STAIR_Y1 - STAIR_Y0, RISE, STAIR_RGB))
    return out


# (name, cx, cy, z_bottom, sx, sy, sz, rgb)
BOXES = (
    # outer walls: both floors in one piece
    _hwall('outer_s', Y0, X0, X1, 0.0, ROOF_Z) + _hwall('outer_n', Y1, X0, X1, 0.0, ROOF_Z)
    + _vwall('outer_w', X0, Y0, Y1, 0.0, ROOF_Z) + _vwall('outer_e', X1, Y0, Y1, 0.0, ROOF_Z)
    # ground floor
    + _hwall('f1_mid', 2.0, X0, X1, 0.0, F1_TOP, doors=[(-3.0, -1.2), (6.0, 7.8)])
    + _vwall('f1_div', 2.0, Y0, 2.0, 0.0, F1_TOP, doors=[(-2.6, -0.8)])
    + [('dropped_ceiling', 7.0, -1.0, 1.9, 5.8, 5.8, F1_TOP - 1.9, (0.9, 0.9, 0.85)),
       ('rubble', -3.0, 5.2, 0.0, 1.6, 1.4, 1.1, (0.45, 0.4, 0.35))]
    + _stairs()
    + _slab('slab', F1_TOP, SLAB, HOLE)
    # first floor
    + _hwall('f2_mid', 2.0, X0, X1, F2_Z, F2_H, doors=[(-3.6, -1.8), (5.0, 6.8)])
    + _vwall('f2_div_s', 2.0, Y0, 2.0, F2_Z, F2_H, doors=[(-2.0, -0.2)])
    + _vwall('f2_div_n', 1.0, 2.0, Y1, F2_Z, F2_H, doors=[(4.6, 6.4)])
    + _slab('roof', ROOF_Z, SLAB, None, (0.7, 0.7, 0.7))
)
# name, model, x, y, z (floor level), yaw     3 on each floor
VICTIMS = [
    ('victim_1', 'victim_sitting', -4.0, -2.5, 0.0, 0.6),
    ('victim_2', 'victim_lying', 7.5, -2.0, 0.0, 1.2),      # under the dropped ceiling
    ('victim_3', 'victim_lying', 0.5, 6.0, 0.0, 2.4),
    ('victim_4', 'victim_lying', -3.5, 5.5, F2_Z, 0.3),
    ('victim_5', 'victim_sitting', -1.0, -2.8, F2_Z, 1.9),
    ('victim_6', 'victim_lying', 4.5, -2.6, F2_Z, 0.0),
]


def link(name, cx, cy, z0, sx, sy, sz, rgb):
    c = f'{rgb[0]} {rgb[1]} {rgb[2]} 1'
    g = f'<geometry><box><size>{sx:.3f} {sy:.3f} {sz:.3f}</size></box></geometry>'
    return (f'<link name="{name}"><pose>{cx:.3f} {cy:.3f} {z0 + sz / 2:.3f} 0 0 0</pose>'
            f'<collision name="c">{g}</collision><visual name="v">{g}<material>'
            f'<ambient>{c}</ambient><diffuse>{c}</diffuse></material></visual></link>')


def building_model():
    out = ['  <model name="two_floor_building"><static>true</static>']
    out += [link(*b) for b in BOXES]
    out.append('</model>')
    for name, model, x, y, z, yaw in VICTIMS:
        out.append(f'    <include><uri>model://{model}</uri><name>{name}</name>'
                   f'<pose>{x} {y} {z} 0 0 {yaw}</pose></include>')
    return '\n'.join(out)


def make_world(base_sdf, world_name='two_floor_site'):
    """building.sdf's physics, light and ground + the new building."""
    sdf = base_sdf.lstrip('﻿')
    sdf, n = re.subn(r'<world\s+name\s*=\s*"[^"]*"', f'<world name="{world_name}"', sdf, count=1)
    if n != 1:
        raise ValueError('no <world name="..."> tag in the base world')
    i = sdf.find('<model name="building">')
    j = sdf.rfind('</world>')
    if i < 0 or j < i:
        raise ValueError('base world has no <model name="building"> block before </world>')
    return sdf[:i] + building_model() + '\n' + sdf[j:]


def boxes3d():
    """(x0, y0, z0, x1, y1, z1) of every box, for offline checks and the height planner tests."""
    return [(cx - sx / 2, cy - sy / 2, z0, cx + sx / 2, cy + sy / 2, z0 + sz)
            for _n, cx, cy, z0, sx, sy, sz, _c in BOXES]


def stair_top(x):
    """Height of the step surface at x along the stairs (0 before, F2_Z after)."""
    if x < STAIR_X0:
        return 0.0
    if x >= STAIR_X1:
        return F2_Z
    return (int((x - STAIR_X0) / RUN) + 1) * RISE
