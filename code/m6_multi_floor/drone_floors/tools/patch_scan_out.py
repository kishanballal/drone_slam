#!/usr/bin/env python3
"""M6: let the Gazebo bridge in slam_drone's m1.launch.py publish the 2D scan on another topic,
and let rf2o in m2a.launch.py read a chosen scan topic (M6: the raw scan, so the laser odometry
never depends on the scan filter).

  ros2 launch ... scan_out:=/scan_raw    -> bridge publishes /scan_raw, M6's scan_filter makes /scan
Without scan_out (every older demo) nothing changes: the bridge publishes /scan as before.
Usage: patch_scan_out.py FILE [FILE ...]   (safe to run again: already patched files are skipped)
"""
import os
import sys

PATCHES = [
    ("remappings=[(scan_gz, '/scan')],",
     "remappings=[(scan_gz, context.launch_configurations.get('scan_out', '/scan'))],"),
    ("parameters=[os.path.join(pkg, 'config', 'rf2o.yaml')],",
     "parameters=[os.path.join(pkg, 'config', 'rf2o.yaml'),\n                    "
     "{'laser_scan_topic': LaunchConfiguration('rf2o_scan', default='/scan')}],"),
]
IMPORT = 'from launch.substitutions import LaunchConfiguration'

ok = False   # True once any file was patched (both are needed: tab 1 checks each)
for f in sys.argv[1:]:
    if not os.path.isfile(f):
        continue
    real = os.path.realpath(f)
    s = open(real).read()
    for old, new in PATCHES:
        if new.split('\n')[0] in s and old not in s:
            print(f'{f}: already patched')
            ok = True
        elif old in s:
            s = s.replace(old, new)
            if 'LaunchConfiguration' in new and IMPORT not in s and \
                    'import LaunchConfiguration' not in s and ' LaunchConfiguration,' not in s:
                s = IMPORT + '\n' + s
            open(real, 'w').write(s)
            print(f'{f}: option added')
            ok = True
sys.exit(0 if ok else 1)   # exit 1: the demo runs without the scan filter
