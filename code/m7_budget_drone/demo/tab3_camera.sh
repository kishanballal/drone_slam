#!/bin/bash
# Tab 3 (M7): depth camera -> 3D map + victim detector, once the drone hovers. Log in media\m7\
source "$(dirname "$0")/env.sh"
sleep 5
until [ -f /tmp/m7_build_done ]; do sleep 2; done
source "$(dirname "$0")/env.sh"     # again, so the freshly built packages are found
sleep 30
echo "== waiting for the drone to reach 1.5 m =="
while true; do
  z=$(timeout 5 ros2 topic echo /fmu/out/vehicle_local_position_v1 --once --field z 2>/dev/null | head -1)
  [[ "$z" =~ ^-?[0-9.]+$ ]] && awk "BEGIN{exit !($z < -1.3)}" && break
  sleep 3
done
if ! gz topic -l 2>/dev/null | grep -q '^/camera/depth_image$'; then
  echo "!! Gazebo has no /camera/depth_image topic. Send Claude a photo of:  gz topic -l | grep -i cam"
fi
echo "== starting depth camera + 3D map + victim detector =="
ros2 launch drone_budget budget.launch.py 2>&1 | tee "$OUT/m7_camera_victims.log" | \
  grep --line-buffered -E "VICTIM|CAMERA|camera|depth|error|Error|saved|PLY|WARN"
exec bash
