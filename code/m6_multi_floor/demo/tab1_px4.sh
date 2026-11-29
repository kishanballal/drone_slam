#!/bin/bash
# Tab 1 (M6): build the two-floor world (building.sdf is not changed), copy models + latest code,
# build, start PX4 + Gazebo (GPS off).
source "$(dirname "$0")/env.sh"
rm -f /tmp/m6_build_done
pkill -f "gz sim"; pkill -x px4; pkill -f "make px4_sitl"; pkill -x MicroXRCEAgent; pkill -x rviz2
pkill -f "ros2 launch"; sleep 2
# an old Gazebo left running (e.g. from another demo) makes PX4 join THAT world: make sure it is gone
pkill -9 -f "gz sim"; pkill -9 -f "gz-sim"; pkill -9 -x px4
for i in $(seq 1 10); do pgrep -f "gz sim" > /dev/null || break; sleep 1; done
pgrep -f "gz sim" > /dev/null && { echo "!! an old Gazebo is still running: close all tabs, run  wsl --shutdown  in PowerShell, then start again"; exec bash; }
GZ=~/PX4-Autopilot/Tools/simulation/gz
echo "== new world: two_floor_site (2 floors, stairs, low ceiling, rubble, 6 victims) =="
cp "$AUTO/code/m0_setup/building.sdf" $GZ/worlds/building.sdf
python3 "$M6/drone_floors/tools/make_two_floor_world.py" $GZ/worlds/building.sdf || { echo "!! world failed: send Claude a photo"; exec bash; }
for m in victim_lying victim_sitting; do rm -rf $GZ/models/$m; cp -r "$M3/slam_drone_m3/models/$m" $GZ/models/; done
echo "== 3D LiDAR: look further down =="
python3 "$M3/demo/lidar_tilt.py" $GZ/models/x500_lidar_3d/model.sdf
echo "== copying latest code + RViz layout, building =="
PKGS="drone_explore drone_planning slam_drone_m3 drone_search drone_floors"
for p in $PKGS; do rm -rf ~/slam_drone/src/$p; done
cp -r "$AUTO/code/m2b_exploration/drone_explore" ~/slam_drone/src/
cp -r "$AUTO/code/m2c_cost_planning/drone_planning" ~/slam_drone/src/
cp -r "$M3/slam_drone_m3" ~/slam_drone/src/
cp -r "$AUTO/code/m4_search_route/drone_search" ~/slam_drone/src/
cp -r "$M6/drone_floors" ~/slam_drone/src/
# the Gazebo bridge may publish the 2D scan as /scan_raw (M6 filters it into /scan); old demos unchanged
rm -f /tmp/m6_scan_out_ok /tmp/m6_rf2o_raw_ok
SD=~/slam_drone/src/slam_drone/launch; SI=~/slam_drone/install/slam_drone/share/slam_drone/launch
python3 "$M6/drone_floors/tools/patch_scan_out.py" $SD/m1.launch.py $SI/m1.launch.py && touch /tmp/m6_scan_out_ok
python3 "$M6/drone_floors/tools/patch_scan_out.py" $SD/m2a.launch.py $SI/m2a.launch.py && touch /tmp/m6_rf2o_raw_ok
R="$M6/demo/m6.rviz"            # see-through 3D view, stairs, route, victims
cp "$R" ~/slam_drone/src/slam_drone/config/m1.rviz
cp "$R" ~/slam_drone/install/slam_drone/share/slam_drone/config/m1.rviz 2>/dev/null
cd ~/slam_drone && colcon build --symlink-install --packages-select $PKGS \
  --allow-overriding $PKGS || { echo "!! BUILD FAILED: send Claude a photo of the lines above"; exec bash; }
source install/setup.bash
ros2 pkg list | grep -q '^drone_floors$' || { echo "!! drone_floors not built: send Claude a photo"; exec bash; }
(cd src/drone_floors && python3 -m pytest -q test 2>&1 | tail -1)
mkdir -p "$OUT" ~/slam_drone/maps; rm -f ~/slam_drone/maps/victims.csv ~/slam_drone/maps/search_route*
touch /tmp/m6_build_done
echo "== starting PX4 + Gazebo in two_floor_site (GPS off) =="
cd ~/PX4-Autopilot
if [ "$1" = "gui" ]; then
  PX4_GZ_WORLD=two_floor_site make px4_sitl gz_x500_lidar_3d_ev
else
  HEADLESS=1 PX4_GZ_WORLD=two_floor_site make px4_sitl gz_x500_lidar_3d_ev
fi
exec bash
