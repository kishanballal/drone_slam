#!/bin/bash
# Tab 4 (M8): same mission as M4/M7 with the camera-only drone (Build D). The camera is now
# its only eye: 2D map, obstacles, 3D map and victims. First one slow turn on the spot so the
# map starts with all four walls, then exploration, then the self-planned search route
# (every room, one turn per stop).
source "$(dirname "$0")/env.sh"
sleep 5
until [ -f /tmp/m8_build_done ]; do sleep 2; done
source "$(dirname "$0")/env.sh"
sleep 40
echo "== waiting for the 3D map from the depth camera =="
until ros2 topic list 2>/dev/null | grep -q '^/map_3d$'; do sleep 3; done
sleep 5
echo "== starting the search-route planner (camera settings) =="
CFG=$(ros2 pkg prefix drone_search)/share/drone_search/config/search_route.yaml
CFG7=$(ros2 pkg prefix drone_budget)/share/drone_budget/config/m7_route.yaml
rm -f /tmp/m8_route.log
ros2 run drone_search search_route --ros-args -r __node:=search_route \
  --params-file "$CFG" --params-file "$CFG7" 2>&1 | tee /tmp/m8_route.log | \
  grep --line-buffered -E "SEARCH ROUTE|stop [0-9]|STOP|turning|== |WARN|ERROR|error" &
sleep 5
echo
echo "############################################################"
echo "  M8: camera-only drone (Build D). START THE RECORDING NOW (Win+Alt+R)."
echo "  In 15 s: one slow turn, then exploration. No LiDAR: the grey 2D map is built from the camera too."
echo "  Orange balls = planned stops (drone turns once at each), red pins = victims."
echo "############################################################"
sleep 15
echo "== one slow turn on the spot (camera is 73 deg wide) =="
timeout -s KILL 30 ros2 run drone_camonly turn --ros-args -p seconds:=13.0 -p rate:=0.5
sleep 2
rm -f /tmp/m8_explore.log
T_START=$(date +%s)
ros2 launch drone_explore explore.launch.py 2>&1 | tee /tmp/m8_explore.log > /dev/null &
until grep -q "Exploration stopped" /tmp/m8_explore.log 2>/dev/null; do
  if [ $(( $(date +%s) - T_START )) -gt 360 ]; then echo "== exploration time limit (6 min) reached =="; break; fi
  grep -h "VICTIM .* FOUND" "$OUT/m8_camera_victims.log" 2>/dev/null | tail -1
  sleep 10
done
pkill -f "explore_lite/explore"; pkill -f "explore.launch.py"
T_EXPLORED=$(date +%s)
echo
echo "== 2D map complete after $((T_EXPLORED - T_START)) s. Planning the search route from it =="
ros2 topic pub -t 3 -r 1 /search_route/start std_msgs/msg/Empty "{}" > /dev/null
until grep -q "SEARCH ROUTE DONE" /tmp/m8_route.log 2>/dev/null; do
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
echo "== saving maps and results to media\\m8 =="
mkdir -p "$OUT"; cd ~/slam_drone/maps
ros2 run nav2_map_server map_saver_cli -f m8_building --ros-args -p use_sim_time:=true \
  -p save_map_timeout:=10.0 && cp m8_building.* "$OUT/"
cp victims.csv search_route.txt search_route.png "$OUT/" 2>/dev/null && echo "victims.csv + search_route.txt/.png saved"
P=$(ls -t map3d_*.ply 2>/dev/null | head -1); [ -n "$P" ] && cp "$P" "$OUT/" && echo "3D map $P saved"
cp /tmp/m8_route.log "$OUT/m8_route.log"
grep -h "FLOW DRIFT" /tmp/m8_stack.log 2>/dev/null | tail -1 | sed "s/.*FLOW/FLOW/" | tee "$OUT/m8_flow_drift.txt"
L=$(ls -t ~/slam_drone/logs/camera_mem_*.csv 2>/dev/null | head -1); [ -n "$L" ] && cp "$L" "$OUT/"
MISSION=$((T_DONE - T_START))
{
  echo "exploration: $((T_EXPLORED - T_START)) s"
  echo "search route: $((T_DONE - T_EXPLORED)) s"
  echo "total mission: $MISSION s"
  echo "Build D battery: ~22 min hover estimate -> mission uses $((MISSION * 100 / 1320)) % of it"
} | tee "$OUT/m8_times.txt"
echo
echo "================= SEARCH ROUTE ================="
grep -h -E "SEARCH ROUTE PLAN|SEARCH ROUTE DONE" /tmp/m8_route.log | sed 's/.*SEARCH/SEARCH/'
echo
echo "================= VICTIMS FOUND ================="
grep -h "VICTIM .* FOUND" "$OUT/m8_camera_victims.log" | sed 's/.*VICTIM/VICTIM/'
echo "(4 victims are hidden in the building; M4 3D LiDAR 4/4, M7 budget drone 4/4)"
echo
echo "=== M8 DONE. Stop the recording. Files: automotive\\media\\m8 ==="
exec bash
