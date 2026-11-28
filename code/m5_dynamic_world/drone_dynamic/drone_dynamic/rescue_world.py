"""M5 world: 'rescue_site', a hospital-style floor that is different from the M0-M4 building.

24 x 18 m, 3 m walls. One east-west corridor (3 m wide, the drone starts in the middle of it),
3 rooms north of it (the middle and east ones joined by an inner door), 2 big rooms south.
All doors 1.8 m. Low furniture (<= 1.0 m, under the 1.5 m flight height) and tall furniture
(>= 1.8 m, seen by the 2D LiDAR). 5 still victims (models from M3) and 3 walking people
(spawned at run time, see config/people.yaml).

    y=9  +-----------+-----------+-----------+
         |  NW ward  |  N office |  NE store |
         |  2 beds   |  table    D  crates   |      D = inner door
    y=1.5+---D-------+-----D-----+-------D---+
         |  corridor (walker 1)    drone (0,0)
   y=-1.5+-------D---------+---------D-------+
         |  SW hall        |  SE ward        |
         |  2 pillars      |  2 beds, shelf  |
    y=-9 +-----------------+-----------------+
       x=-12               0                 12
"""
import re

T = 0.2       # wall thickness
H = 3.0       # wall height

# (name, x, y, size_x, size_y, size_z, rgb)
WALL_RGB = (0.82, 0.82, 0.80)
WALLS = [
    ('outer_n', 0.0, 9.0, 24.2, T, H), ('outer_s', 0.0, -9.0, 24.2, T, H),
    ('outer_e', 12.0, 0.0, T, 18.2, H), ('outer_w', -12.0, 0.0, T, 18.2, H),
    # corridor north wall, doors at x = -8, 0, 8
    ('cn_1', -10.45, 1.5, 3.1, T, H), ('cn_2', -4.0, 1.5, 6.2, T, H),
    ('cn_3', 4.0, 1.5, 6.2, T, H), ('cn_4', 10.45, 1.5, 3.1, T, H),
    # corridor south wall, doors at x = -6, 6
    ('cs_1', -9.45, -1.5, 5.1, T, H), ('cs_2', 0.0, -1.5, 10.2, T, H), ('cs_3', 9.45, -1.5, 5.1, T, H),
    # room dividers (x = 4 has an inner door at y = 5.5)
    ('div_nw', -4.0, 5.25, T, 7.5, H),
    ('div_ne_a', 4.0, 3.05, T, 3.1, H), ('div_ne_b', 4.0, 7.7, T, 2.6, H),
    ('div_s', 0.0, -5.25, T, 7.5, H),
]
FURNITURE = [
    # low: under the drone, invisible to the 2D LiDAR, seen by the 3D LiDAR (flat tops -> not victims)
    ('bed_nw_1', -10.0, 7.9, 2.0, 0.9, 0.6, (0.9, 0.9, 1.0)),
    ('bed_nw_2', -6.3, 7.9, 2.0, 0.9, 0.6, (0.9, 0.9, 1.0)),
    ('table_n', -1.5, 6.8, 1.2, 0.8, 0.75, (0.5, 0.3, 0.2)),
    ('crate_ne_1', 10.4, 3.0, 1.0, 1.0, 1.0, (0.6, 0.5, 0.2)),
    ('crate_ne_2', 6.0, 8.2, 1.0, 1.0, 1.0, (0.6, 0.5, 0.2)),
    ('table_sw', -2.0, -7.6, 1.2, 0.8, 0.75, (0.5, 0.3, 0.2)),
    ('bed_se_1', 3.0, -8.1, 2.0, 0.9, 0.6, (0.9, 0.9, 1.0)),
    ('bed_se_2', 7.0, -8.1, 2.0, 0.9, 0.6, (0.9, 0.9, 1.0)),
    # tall: in the 2D map like walls
    ('pillar_sw_1', -8.0, -5.0, 0.5, 0.5, H, (0.7, 0.5, 0.3)),
    ('pillar_sw_2', -4.0, -5.0, 0.5, 0.5, H, (0.7, 0.5, 0.3)),
    ('cabinet_n', 3.3, 8.4, 1.0, 0.5, 2.0, (0.4, 0.4, 0.5)),
    ('shelf_se', 11.5, -5.0, 0.5, 2.0, 1.9, (0.5, 0.3, 0.2)),
]
# name, model, x, y, yaw   (>= 1 m from walls, >= 1.5 m from walking people, off the doorways)
VICTIMS = [
    ('victim_1', 'victim_sitting', -8.5, 4.5, 0.4),      # NW ward
    ('victim_2', 'victim_lying', 1.5, 4.4, 0.0),         # N office
    ('victim_3', 'victim_sitting', 10.3, 7.3, -2.2),     # NE store, behind the crates
    ('victim_4', 'victim_lying', -10.0, -7.0, 1.57),     # SW hall, far corner
    ('victim_5', 'victim_lying', 8.6, -4.4, 0.0),        # SE ward
]
# walking people: name, spawn x, y, axis, length (m, positive direction first), speed (m/s)
PEOPLE = [
    ('person_1', -10.5, -0.7, 'x', 8.0, 0.4),   # corridor, west half
    ('person_2', 2.0, -5.8, 'x', 5.0, 0.3),     # SE ward, between the beds and the door
    ('person_3', 6.2, 3.6, 'y', 3.4, 0.3),      # NE store, past the inner door
]


def link(name, x, y, sx, sy, sz, rgb):
    c = f'{rgb[0]} {rgb[1]} {rgb[2]} 1'
    g = f'<geometry><box><size>{sx:.2f} {sy:.2f} {sz:.2f}</size></box></geometry>'
    return (f'<link name="{name}"><pose>{x:.2f} {y:.2f} {sz / 2:.2f} 0 0 0</pose>'
            f'<collision name="c">{g}</collision><visual name="v">{g}<material>'
            f'<ambient>{c}</ambient><diffuse>{c}</diffuse></material></visual></link>')


def building_model():
    out = ['  <model name="rescue_building"><static>true</static>']
    out += [link(n, x, y, sx, sy, sz, WALL_RGB) for n, x, y, sx, sy, sz in WALLS]
    out += [link(*f) for f in FURNITURE]
    out.append('</model>')
    for name, model, x, y, yaw in VICTIMS:
        out.append(f'    <include><uri>model://{model}</uri><name>{name}</name>'
                   f'<pose>{x} {y} 0 0 0 {yaw}</pose></include>')
    return '\n'.join(out)


def make_world(base_sdf, world_name='rescue_site'):
    """Take building.sdf (physics, plugins, light, ground) and swap in the new building."""
    sdf = base_sdf.lstrip('﻿')
    sdf, n = re.subn(r'<world\s+name\s*=\s*"[^"]*"', f'<world name="{world_name}"', sdf, count=1)
    if n != 1:
        raise ValueError('no <world name="..."> tag in the base world')
    i = sdf.find('<model name="building">')
    j = sdf.rfind('</world>')
    if i < 0 or j < i:
        raise ValueError('base world has no <model name="building"> block before </world>')
    return sdf[:i] + building_model() + '\n' + sdf[j:]


def boxes():
    """All static boxes as (x0, y0, x1, y1, height), for offline checks."""
    out = []
    for n, x, y, sx, sy, sz in WALLS:
        out.append((x - sx / 2, y - sy / 2, x + sx / 2, y + sy / 2, sz))
    for n, x, y, sx, sy, sz, _ in FURNITURE:
        out.append((x - sx / 2, y - sy / 2, x + sx / 2, y + sy / 2, sz))
    return out
