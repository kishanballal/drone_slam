#!/bin/bash
# Tab 3 (M6): once the drone hovers: height planner, floor manager (stairs), per-floor 3D map +
# victims + search route, see-through view (all in m6.launch.py). Log: media\m6\m6_run.log
source "$(dirname "$0")/env.sh"
sleep 5
until [ -f /tmp/m6_build_done ]; do sleep 2; done
source "$(dirname "$0")/env.sh"
sleep 30
echo "== waiting for the drone to reach 1.5 m =="
while true; do
  z=$(timeout 5 ros2 topic echo /fmu/out/vehicle_local_position_v1 --once --field z 2>/dev/null | head -1)
  [[ "$z" =~ ^-?[0-9.]+$ ]] && awk "BEGIN{exit !($z < -1.3)}" && break
  sleep 3
done
echo "== height planner, stairs, 3D map, victims, route planner start =="
ros2 launch drone_floors m6.launch.py 2>&1 | tee "$LOG" | \
  grep --line-buffered -E "VICTIM|HEIGHT|STAIRS|CLIMB|FLOOR|SEARCH ROUTE|search route reset|off the stairs|landing spot|2D map|stairs|error|Error|ERROR"
exec bash
