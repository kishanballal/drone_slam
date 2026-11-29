#!/bin/bash
# Tab 4 (M6): floor 1: explore (height changes under the low ceiling / over the rubble), own search
# route -> find the stairs and fly up along them -> floor 2: new map, explore, search route ->
# see-through 3D view, save everything, land on floor 2.
source "$(dirname "$0")/env.sh"
sleep 5
until [ -f /tmp/m6_build_done ]; do sleep 2; done
source "$(dirname "$0")/env.sh"
sleep 40
echo "== waiting for the 3D map, height planner and route planner =="
until ros2 topic list 2>/dev/null | grep -q '^/map_3d$'; do sleep 3; done
until grep -q "search_route ready" "$LOG" 2>/dev/null; do sleep 2; done
sleep 5
count() { grep -c "$1" "$LOG" 2>/dev/null; }
last_height() { grep -h "HEIGHT" "$LOG" | tail -1 | sed 's/.*HEIGHT/HEIGHT/'; }

explore_floor() {   # $1 = floor number, $2 = time cap (s)
  rm -f /tmp/m6_explore.log
  local t0=$(date +%s)
  ros2 launch drone_explore explore.launch.py 2>&1 | tee /tmp/m6_explore.log > /dev/null &
  until grep -q "Exploration stopped" /tmp/m6_explore.log 2>/dev/null; do
    if [ $(( $(date +%s) - t0 )) -gt $2 ]; then echo "== floor $1: exploration time limit ($2 s) =="; break; fi
    echo "  floor $1 exploring... $(( $(date +%s) - t0 )) s | victims: $(count 'VICTIM .* FOUND') | $(last_height)"
    sleep 20
  done
  pkill -f "explore_lite/explore"; pkill -f "explore.launch.py"
  sleep 3
}

route_floor() {     # $1 = floor number, $2 = how many SEARCH ROUTE DONE lines to wait for
  echo "== floor $1: planning and flying its own search route =="
  ros2 topic pub -t 3 -r 1 /search_route/start std_msgs/msg/Empty "{}" > /dev/null
  local t0=$(date +%s)
  until [ "$(count 'SEARCH ROUTE DONE')" -ge $2 ]; do
    if [ $(( $(date +%s) - t0 )) -gt 600 ]; then echo "== route time limit (10 min) =="; break; fi
    sleep 5
  done
}

save_2d_map() {     # $1 = file name
  (cd ~/slam_drone/maps && ros2 run nav2_map_server map_saver_cli -f "$1" --ros-args \
     -p use_sim_time:=true -p save_map_timeout:=10.0 > /dev/null 2>&1 && cp "$1".* "$OUT/" && echo "2D map $1 saved")
}

echo
echo "############################################################"
echo "  M6: two floors + stairs. Low ceiling and rubble on floor 1. 6 victims (3 per floor)."
echo "  START THE RECORDING NOW (Win+Alt+R). Exploration starts in 15 s."
echo "  Watch the drone fly LOWER under the low ceiling and HIGHER over the rubble,"
echo "  then find the stairs (orange path) and fly up along them to floor 2."
echo "############################################################"
sleep 15
T0=$(date +%s)
explore_floor 1 300
T1=$(date +%s)
route_floor 1 1
T2=$(date +%s)
save_2d_map m6_floor1
cp ~/slam_drone/maps/search_route.txt "$OUT/search_route_floor1.txt" 2>/dev/null
cp ~/slam_drone/maps/search_route.png "$OUT/search_route_floor1.png" 2>/dev/null

echo
echo "== looking for the stairs and climbing to floor 2 =="
ros2 topic pub --once /floors/climb std_msgs/msg/Empty "{}" > /dev/null
until grep -q -E "FLOOR 2 REACHED|NO STAIRS FOUND|CLIMB STUCK" "$LOG" 2>/dev/null; do
  if [ $(( $(date +%s) - T2 )) -gt 300 ]; then echo "== climb time limit (5 min) =="; break; fi
  sleep 3
done
T3=$(date +%s)
if grep -q "FLOOR 2 REACHED" "$LOG"; then
  echo "== floor 2 reached after $((T3 - T2)) s. New 2D map for this floor; exploring in 10 s =="
  sleep 10
  explore_floor 2 300
  T4=$(date +%s)
  route_floor 2 2
else
  echo "!! did not reach floor 2: send Claude a photo of tab 3"
  T4=$(date +%s)
fi
T5=$(date +%s)

echo "== see-through 3D view (roof cut away) =="
ros2 topic pub -t 3 -r 1 --qos-durability transient_local /map_view/glass std_msgs/msg/Bool "{data: true}" > /dev/null
sleep 3
echo "== saving the 3D map =="
ros2 service call /map_3d/save std_srvs/srv/Trigger "{}" | grep -E "success|message"
save_2d_map m6_floor2
echo "== landing (on floor 2, on the solid-floor spot next to the stairs) =="
# height planner + victim search off while landing (run 2: they kept working during the landing)
ros2 topic pub -t 3 -r 2 /drone/height_hold std_msgs/msg/Bool "{data: true}" > /dev/null
ros2 topic pub --once /drone/land std_msgs/msg/Empty "{}"
sleep 10
cd ~/slam_drone/maps
cp victims.csv "$OUT/" 2>/dev/null && echo "victims.csv saved"
cp search_route.txt "$OUT/search_route_floor2.txt" 2>/dev/null
cp search_route.png "$OUT/search_route_floor2.png" 2>/dev/null
P=$(ls -t map3d_*.ply 2>/dev/null | head -1); [ -n "$P" ] && cp "$P" "$OUT/" && echo "3D map $P saved"
{
  echo "floor 1 exploration: $((T1 - T0)) s"
  echo "floor 1 search route: $((T2 - T1)) s"
  echo "stairs found + climb: $((T3 - T2)) s"
  echo "floor 2 exploration + search route: $((T5 - T3)) s"
  echo "total mission: $((T5 - T0)) s"
} | tee "$OUT/m6_times.txt"
echo
echo "================= FLIGHT HEIGHT ================="
grep -h "HEIGHT" "$LOG" | sed 's/.*HEIGHT/HEIGHT/' | grep -E "lower|higher" | head -8
echo
echo "================= STAIRS ================="
grep -h -E "STAIRS FOUND|CLIMBING|CLIMB STUCK|off the stairs|FLOOR 2 REACHED|NO STAIRS|2D map" "$LOG" | sed 's/.*\]: //'
echo
echo "================= SEARCH ROUTES ================="
grep -h -E "SEARCH ROUTE PLAN|SEARCH ROUTE DONE" "$LOG" | sed 's/.*SEARCH/SEARCH/'
echo
echo "================= VICTIMS FOUND ================="
grep -h "VICTIM .* FOUND" "$LOG" | sed 's/.*VICTIM/VICTIM/'
echo "(6 victims: 3 on each floor)"
echo
echo "=== M6 DONE. Stop the recording. Files: automotive\\media\\m6 ==="
exec bash
