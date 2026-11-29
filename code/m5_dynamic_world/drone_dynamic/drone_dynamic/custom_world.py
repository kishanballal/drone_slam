"""Run the drone in ANY building: turn someone else's Gazebo file into a PX4-ready world.

Input can be
  - a full Gazebo world (.sdf / .world): its buildings, furniture, people (<actor>) and models
    are kept; its physics, plugins, sun, ground and GUI settings are replaced by ours (from
    building.sdf, which we know works with PX4 + our sensors), or
  - a single <model> file (e.g. a building exported from Blender/SketchUp/Onshape as SDF).
Optional: our victim models placed at given spots, so victim detection can be shown too.

The drone always starts at the world point given as spawn (PX4_GZ_MODEL_POSE); the SLAM map's
origin is wherever it starts, so nothing else needs to know the layout.
"""
import math
import re
import xml.etree.ElementTree as ET

WORLD_NAME = 'custom_site'
# world children we replace with our own (they would clash with PX4 / our sensor setup)
DROP_TAGS = {'physics', 'plugin', 'scene', 'gui', 'spherical_coordinates', 'gravity',
             'magnetic_field', 'atmosphere', 'wind', 'light'}
DROP_NAMES = ('ground_plane', 'ground', 'sun')


def _is_ground_or_sun(el):
    name = (el.get('name') or '').lower()
    uri = ''
    u = el.find('uri')
    if u is not None and u.text:
        uri = u.text.lower()
    n = el.find('name')
    if n is not None and n.text:
        name = n.text.lower()
    return name in DROP_NAMES or uri.endswith(('/ground_plane', '/sun', 'ground_plane', '//sun'))


def extract_content(user_sdf):
    """Return (list of XML strings to put in our world, notes for the user)."""
    root = ET.fromstring(user_sdf.lstrip('﻿').encode())
    notes = []
    world = root.find('world') if root.tag == 'sdf' else (root if root.tag == 'world' else None)
    if world is None:
        models = root.findall('model') if root.tag == 'sdf' else ([root] if root.tag == 'model' else [])
        if not models:
            raise ValueError('no <world> or <model> found in the file')
        notes.append(f'model file: using {len(models)} model(s) as the building')
        items = models
    else:
        items = []
        dropped = set()
        for el in world:
            if el.tag in DROP_TAGS:
                dropped.add(el.tag)
                continue
            if el.tag in ('model', 'include') and _is_ground_or_sun(el):
                dropped.add('ground/sun')
                continue
            items.append(el)
        if dropped:
            notes.append('replaced with ours: ' + ', '.join(sorted(dropped)))
    out = []
    kinds = {}
    for el in items:
        kinds[el.tag] = kinds.get(el.tag, 0) + 1
        out.append(ET.tostring(el, encoding='unicode'))
    notes.append('kept: ' + ', '.join(f'{v} {k}' for k, v in sorted(kinds.items())))
    text = '\n'.join(out)
    if 'fuel.gazebosim.org' in text or 'fuel.ignitionrobotics.org' in text:
        notes.append('WARNING: uses Gazebo Fuel models (downloaded from the internet on first run)')
    for uri in sorted(set(re.findall(r'model://([\w\-]+)', text))):
        notes.append(f'needs model "{uri}" (give its folder with --models if it is not a PX4/Gazebo model)')
    if '<actor' in text:
        notes.append('has animated <actor> people: they show up in the scans like the M5 walkers')
    return out, notes


def victim_includes(victims):
    """victims: list of (x, y, kind) with kind 'lying' or 'sitting'."""
    out = []
    for i, (x, y, kind) in enumerate(victims, 1):
        if kind not in ('lying', 'sitting'):
            raise ValueError(f'victim kind must be lying or sitting, not {kind!r}')
        out.append(f'<include><uri>model://victim_{kind}</uri><name>victim_{i}</name>'
                   f'<pose>{x} {y} 0 0 0 {0.5 * i}</pose></include>')
    return out


def parse_victims(text):
    """'x,y,lying/x,y,sitting' (or ';' between victims) -> [(x, y, kind), ...]"""
    out = []
    for part in filter(None, (p.strip() for p in re.split(r'[;/]', text or ''))):
        x, y, kind = [s.strip() for s in part.split(',')]
        out.append((float(x), float(y), kind.lower()))
    return out


def make_custom_world(base_sdf, user_sdf, victims=()):
    """Our building.sdf world settings + the user's building (+ optional victims)."""
    content, notes = extract_content(user_sdf)
    sdf = base_sdf.lstrip('﻿')
    sdf, n = re.subn(r'<world\s+name\s*=\s*"[^"]*"', f'<world name="{WORLD_NAME}"', sdf, count=1)
    if n != 1:
        raise ValueError('base world has no <world name=...>')
    i = sdf.find('<model name="building">')
    j = sdf.rfind('</world>')
    if i < 0 or j < i:
        raise ValueError('base world has no <model name="building"> block')
    body = '\n'.join(['  <!-- custom building -->'] + content + victim_includes(list(victims)))
    return sdf[:i] + body + '\n' + sdf[j:], notes


def victims_param(victims, spawn=(0.0, 0.0)):
    """ground_truth_xy for the victim detector, in the drone's map frame (origin = spawn)."""
    flat = [float(v) for x, y, _ in victims for v in (x - spawn[0], y - spawn[1])]
    return flat or [0.0]


def _pose2d(el):
    """(x, y, yaw) of an element's <pose> (0,0,0 if none)."""
    p = el.find('pose')
    if p is None or not (p.text or '').split():
        return 0.0, 0.0, 0.0
    v = [float(t) for t in p.text.split()] + [0.0] * 6
    return v[0], v[1], v[5]


def _compose(a, b):
    x, y, t = a
    return (x + math.cos(t) * b[0] - math.sin(t) * b[1],
            y + math.sin(t) * b[0] + math.cos(t) * b[1], t + b[2])


def solid_boxes(user_sdf):
    """2D footprints of the box collisions: list of (cx, cy, yaw, sx, sy, sz, top_z, name)."""
    root = ET.fromstring(user_sdf.lstrip('\ufeff').encode())
    out = []
    for model in root.iter('model'):
        if _is_ground_or_sun(model):
            continue
        mp = _pose2d(model)
        mz = _z(model)
        for link in model.findall('link'):
            lp = _compose(mp, _pose2d(link))
            lz = mz + _z(link)
            for col in link.findall('collision'):
                size = col.find('geometry/box/size')
                if size is None or not size.text:
                    continue
                sx, sy, sz = [float(t) for t in size.text.split()]
                cx, cy, yaw = _compose(lp, _pose2d(col))
                cz = lz + _z(col)
                out.append((cx, cy, yaw, sx, sy, sz, cz + sz / 2, model.get('name', '')))
    return out


def _z(el):
    p = el.find('pose')
    if p is None or not (p.text or '').split():
        return 0.0
    v = p.text.split()
    return float(v[2]) if len(v) > 2 else 0.0


def clearance(boxes, x, y):
    """Distance from (x, y) to the nearest box footprint (0 = inside)."""
    best = float('inf')
    for cx, cy, yaw, sx, sy, *_ in boxes:
        c, s = math.cos(yaw), math.sin(yaw)
        lx = c * (x - cx) + s * (y - cy)
        ly = -s * (x - cx) + c * (y - cy)
        dx = max(abs(lx) - sx / 2, 0.0)
        dy = max(abs(ly) - sy / 2, 0.0)
        best = min(best, math.hypot(dx, dy))
    return best


def spawn_warnings(user_sdf, spawn, victims=()):
    """Cheap sanity checks people get wrong when they hand over a world."""
    boxes = [b for b in solid_boxes(user_sdf) if b[6] > 0.3]   # ignore rugs / thin floors
    warn = []
    if not boxes:
        return ['no box walls found (mesh building?): could not check the start spot']
    d = clearance(boxes, *spawn)
    if d < 0.8:
        warn.append(f'WARNING: start spot {spawn} is only {d:.2f} m from a wall/box: pick a spot '
                    'with 0.8 m free all round')
    for i, (x, y, _k) in enumerate(victims, 1):
        if clearance(boxes, x, y) < 0.3:
            warn.append(f'WARNING: victim_{i} at ({x}, {y}) is inside/touching a wall or box')
    return warn
