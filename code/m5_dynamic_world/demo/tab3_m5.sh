#!/bin/bash
# Tab 3: once the drone hovers: walking people + people tracker + people filter + 3D map +
# victim detector + search-route planner (all in m5.launch.py). Log saved to media\m5\m5_run.log
source "$(dirname "$0")/env.sh"
sleep 5
until [ -f /tmp/m5_build_done ]; do sleep 2; done
source "$(dirname "$0")/env.sh"
sleep 30
echo "== waiting for the drone to reach 1.5 m =="
while true; do
  z=$(timeout 5 ros2 topic echo /fmu/out/vehicle_local_position_v1 --once --field z 2>/dev/null | head -1)
  [[ "$z" =~ ^-?[0-9.]+$ ]] && awk "BEGIN{exit !($z < -1.3)}" && break
  sleep 3
done
echo "== people start walking; tracker, 3D map, victim detector, route planner start =="
ros2 launch drone_dynamic m5.launch.py $LAUNCH_ARGS 2>&1 | tee "$OUT/m5_run.log" | \
  grep --line-buffered -E "VICTIM|DYNAMIC OBSTACLE #[0-9]+ detected|PEOPLE FILTER|SEARCH ROUTE|STOP |waits|error|Error|ERROR"
exec bash
