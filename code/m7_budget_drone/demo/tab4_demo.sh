#!/bin/bash
# Tab 4 (M7): same mission as M4 with the budget drone. Exploration builds the 2D map,
# then the drone plans its own search route. The camera only looks ahead (73 deg), so the
# route covers every room and the drone turns once slowly at each stop.
source "$(dirname "$0")/env.sh"
sleep 5
until [ -f /tmp/m7_build_done ]; do sleep 2; done
source "$(dirname "$0")/env.sh"
sleep 40
echo "== waiting for the 3D map from the depth camera =="
until ros2 topic list 2>/dev/null | grep -q '^/map_3d$'; do sleep 3; done
sleep 5
echo "== starting the search-route planner (camera settings) =="
CFG=$(ros2 pkg prefix drone_search)/share/drone_search/config/search_route.yaml
CFG7=$(ros2 pkg prefix drone_budget)/share/drone_budget/config/m7_route.yaml
rm -f /tmp/m7_route.log
ros2 run drone_search search_route --ros-args -r __node:=search_route \
  --params-file "$CFG" --params-file "$CFG7" 2>&1 | tee /tmp/m7_route.log | \
  grep --line-buffered -E "SEARCH ROUTE|stop [0-9]|STOP|turning|== |WARN|ERROR|error" &
sleep 5
echo
echo "############################################################"
echo "  M7: budget drone (Build C). START THE RECORDING NOW (Win+Alt+R)."
echo "  Exploration starts in 15 s. Coloured dots = 3D map from the depth camera."
echo "  Orange balls = planned stops (drone turns once at each), red pins = victims."
echo "############################################################"
sleep 15
rm -f /tmp/m7_explore.log
T_START=$(date +%s)
ros2 launch drone_explore explore.launch.py 2>&1 | tee /tmp/m7_explore.log > /dev/null &
until grep -q "Exploration stopped" /tmp/m7_explore.log 2>/dev/null; do
  if [ $(( $(date +%s) - T_START )) -gt 240 ]; then echo "== exploration time limit (4 min) reached =="; break; fi
  grep -h "VICTIM .* FOUND" "$OUT/m7_camera_victims.log" 2>/dev/null | tail -1
  sleep 10
done
pkill -f "explore_lite/explore"; pkill -f "explore.launch.py"
T_EXPLORED=$(date +%s)
echo
echo "== 2D map complete after $((T_EXPLORED - T_START)) s. Planning the search route from it =="
ros2 topic pub -t 3 -r 1 /search_route/start std_msgs/msg/Empty "{}" > /dev/null
until grep -q "SEARCH ROUTE DONE" /tmp/m7_route.log 2>/dev/null; do
  if [ $(( $(date +%s) - T_EXPLORED )) -gt 900 ]; then echo "== route time limit (15 min) reached =="; break; fi
  sleep 5
done
T_DONE=$(date +%s)
sleep 3
echo "== saving the 3D map =="
ros2 service call /map_3d/save std_srvs/srv/Trigger "{}" | grep -E "success|message"
echo "== landing =="
ros2 topic pub --once /drone/land std_msgs/msg/Empty "{}"
sleep 10
pkill -f "drone_search/search_route"
echo "== saving maps and results to media\\m7 =="
mkdir -p "$OUT"; cd ~/slam_drone/maps
ros2 run nav2_map_server map_saver_cli -f m7_building --ros-args -p use_sim_time:=true \
  -p save_map_timeout:=10.0 && cp m7_building.* "$OUT/"
cp victims.csv search_route.txt search_route.png "$OUT/" 2>/dev/null && echo "victims.csv + search_route.txt/.png saved"
P=$(ls -t map3d_*.ply 2>/dev/null | head -1); [ -n "$P" ] && cp "$P" "$OUT/" && echo "3D map $P saved"
cp /tmp/m7_route.log "$OUT/m7_route.log"
L=$(ls -t ~/slam_drone/logs/camera_mem_*.csv 2>/dev/null | head -1); [ -n "$L" ] && cp "$L" "$OUT/"
MISSION=$((T_DONE - T_START))
{
  echo "exploration: $((T_EXPLORED - T_START)) s"
  echo "search route: $((T_DONE - T_EXPLORED)) s"
  echo "total mission: $MISSION s"
  echo "Build C battery: ~21 min hover estimate -> mission uses $((MISSION * 100 / 1260)) % of it"
} | tee "$OUT/m7_times.txt"
echo
echo "================= SEARCH ROUTE ================="
grep -h -E "SEARCH ROUTE PLAN|SEARCH ROUTE DONE" /tmp/m7_route.log | sed 's/.*SEARCH/SEARCH/'
echo
echo "================= VICTIMS FOUND ================="
grep -h "VICTIM .* FOUND" "$OUT/m7_camera_victims.log" | sed 's/.*VICTIM/VICTIM/'
echo "(4 victims are hidden in the building; M4 with the 3D LiDAR found 4/4)"
echo
echo "=== M7 DONE. Stop the recording. Files: automotive\\media\\m7 ==="
exec bash
