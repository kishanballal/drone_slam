#!/bin/bash
# Tab 1: build the NEW rescue_site world (building.sdf is not changed), copy models + latest code,
# build, start PX4 + Gazebo (GPS off).
source "$(dirname "$0")/env.sh"
rm -f /tmp/m5_build_done /tmp/m5_custom.env
pkill -f "gz sim"; pkill -x px4; pkill -f "make px4_sitl"; pkill -x MicroXRCEAgent; pkill -x rviz2
pkill -f "ros2 launch"; sleep 2
GZ=~/PX4-Autopilot/Tools/simulation/gz
echo "== new world: rescue_site (6 rooms, 5 still victims) =="
cp "$AUTO/code/m0_setup/building.sdf" $GZ/worlds/building.sdf
python3 "$M5/drone_dynamic/tools/make_rescue_world.py" $GZ/worlds/building.sdf || { echo "!! world failed: send Claude a photo"; exec bash; }
for m in victim_lying victim_sitting; do rm -rf $GZ/models/$m; cp -r "$M3/slam_drone_m3/models/$m" $GZ/models/; done
rm -rf $GZ/models/person_walker; cp -r "$M5/drone_dynamic/models/person_walker" $GZ/models/
echo "== 3D LiDAR: look further down =="
python3 "$M3/demo/lidar_tilt.py" $GZ/models/x500_lidar_3d/model.sdf
echo "== copying latest code + RViz layout, building =="
PKGS="drone_explore drone_planning slam_drone_m3 drone_search drone_dynamic"
for p in $PKGS; do rm -rf ~/slam_drone/src/$p; done
cp -r "$AUTO/code/m2b_exploration/drone_explore" ~/slam_drone/src/
cp -r "$AUTO/code/m2c_cost_planning/drone_planning" ~/slam_drone/src/
cp -r "$M3/slam_drone_m3" ~/slam_drone/src/
cp -r "$AUTO/code/m4_search_route/drone_search" ~/slam_drone/src/
cp -r "$M5/drone_dynamic" ~/slam_drone/src/
R="$AUTO/code/m4_search_route/demo/m4.rviz"     # already shows people, route and victims
cp "$R" ~/slam_drone/src/slam_drone/config/m1.rviz
cp "$R" ~/slam_drone/install/slam_drone/share/slam_drone/config/m1.rviz 2>/dev/null
cd ~/slam_drone && colcon build --symlink-install --packages-select $PKGS \
  --allow-overriding $PKGS || { echo "!! BUILD FAILED: send Claude a photo of the lines above"; exec bash; }
source install/setup.bash
ros2 pkg list | grep -q '^drone_dynamic$' || { echo "!! drone_dynamic not built: send Claude a photo"; exec bash; }
(cd src/drone_dynamic && python3 -m pytest -q test 2>&1 | tail -1)
mkdir -p "$OUT" ~/slam_drone/maps; rm -f ~/slam_drone/maps/victims.csv ~/slam_drone/maps/search_route.*
touch /tmp/m5_build_done
echo "== starting PX4 + Gazebo in rescue_site (GPS off) =="
cd ~/PX4-Autopilot
if [ "$1" = "gui" ]; then
  PX4_GZ_WORLD=rescue_site make px4_sitl gz_x500_lidar_3d_ev
else
  HEADLESS=1 PX4_GZ_WORLD=rescue_site make px4_sitl gz_x500_lidar_3d_ev
fi
exec bash
