#!/usr/bin/env python3
"""Let m1.launch.py take another slam_toolbox params file: slam_params:=<file>.
Default stays slam_toolbox_m1.yaml, so M1-M7 behave exactly as before. Safe to run again."""
import os
import sys

path = os.path.expanduser(sys.argv[1])
s = open(path).read()
old = "launch_arguments={'use_sim_time': 'true', 'slam_params_file': slam_params}.items()),"
new = ("launch_arguments={'use_sim_time': 'true', 'slam_params_file':\n"
       "                              LaunchConfiguration('slam_params', default=slam_params)}.items()),")
if "LaunchConfiguration('slam_params'" in s:
    print('m1.launch.py already takes slam_params')
elif old in s:
    open(path, 'w').write(s.replace(old, new))
    print('m1.launch.py: added slam_params argument (default unchanged)')
else:
    print('!! m1.launch.py: slam_toolbox include not found. Send Claude a photo.')
    sys.exit(1)
