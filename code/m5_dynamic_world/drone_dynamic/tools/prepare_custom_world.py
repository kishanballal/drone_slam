#!/usr/bin/env python3
"""Make PX4-ready custom_site.sdf from any Gazebo world/model file.

  python3 prepare_custom_world.py WORLD_OR_MODEL.sdf BUILDING_SDF_DIR [--spawn x,y]
        [--models DIR] [--victims "x,y,lying/x,y,sitting"] [--params-in F --params-out F]
Writes BUILDING_SDF_DIR/custom_site.sdf (building.sdf there is only read).
--spawn      : where the drone starts in that world (checked against the box walls).
--models DIR : folder with the file's own models (each sub-folder = one model), copied to PX4.
--params-out : params file with the victims as ground truth (map frame = relative to spawn).
"""
import argparse
import os
import re
import shutil
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
from drone_dynamic.custom_world import (make_custom_world, parse_victims,  # noqa: E402
                                        spawn_warnings, victims_param)

ap = argparse.ArgumentParser()
ap.add_argument('user_file')
ap.add_argument('worlds_dir')
ap.add_argument('--spawn', default='0,0')
ap.add_argument('--models', default='')
ap.add_argument('--victims', default='')
ap.add_argument('--params-in', default='')
ap.add_argument('--params-out', default='')
a = ap.parse_args()

worlds = os.path.expanduser(a.worlds_dir)
with open(os.path.join(worlds, 'building.sdf'), encoding='utf-8') as f:
    base = f.read()
with open(os.path.expanduser(a.user_file), encoding='utf-8-sig') as f:
    user = f.read()
spawn = tuple(float(v) for v in a.spawn.split(',')[:2])
victims = parse_victims(a.victims)
try:
    sdf, notes = make_custom_world(base, user, victims)
except Exception as e:  # noqa: BLE001
    print('!! could not read that world file:', e)
    sys.exit(1)
out = os.path.join(worlds, 'custom_site.sdf')
with open(out, 'w', encoding='utf-8') as f:
    f.write(sdf)
print('wrote', out)
for n in notes + spawn_warnings(user, spawn, victims):
    print('  ' + n)
print(f'  drone starts at ({spawn[0]}, {spawn[1]})')
for i, (x, y, k) in enumerate(victims, 1):
    print(f'  victim_{i} {k} at ({x}, {y})')
if a.models and os.path.isdir(a.models):
    dst = os.path.join(os.path.dirname(worlds.rstrip('/')), 'models')
    for m in sorted(os.listdir(a.models)):
        src = os.path.join(a.models, m)
        if os.path.isdir(src):
            shutil.rmtree(os.path.join(dst, m), ignore_errors=True)
            shutil.copytree(src, os.path.join(dst, m))
            print('  model copied:', m)
if a.params_out:
    with open(a.params_in, encoding='utf-8') as f:
        txt = f.read()
    gt = victims_param(victims, spawn)
    txt, n = re.subn(r'ground_truth_xy:\s*\[[^\]]*\]',
                     'ground_truth_xy: [' + ', '.join(f'{v:.2f}' for v in gt) + ']', txt)
    if n == 0:
        print('!! no ground_truth_xy in', a.params_in)
        sys.exit(1)
    with open(a.params_out, 'w', encoding='utf-8') as f:
        f.write(txt)
    print('  detector params:', a.params_out)
