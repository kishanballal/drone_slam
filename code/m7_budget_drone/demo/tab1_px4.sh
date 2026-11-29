#!/bin/bash
# Tab 1 (M7): budget drone (Build C) airframe + model, victims world (same as M3/M4),
# copy latest code, build, start PX4 + Gazebo (GPS off).
# First run: PX4 rebuilds for the new airframe (a few minutes).
source "$(dirname "$0")/env.sh"
rm -f /tmp/m7_build_done
pkill -f "gz sim"; pkill -x px4; pkill -f "make px4_sitl"; pkill -x MicroXRCEAgent; pkill -x rviz2
pkill -f "ros2 launch"; pkill -f parameter_bridge; sleep 2
GZ=~/PX4-Autopilot/Tools/simulation/gz
echo "== budget drone: airframe 4095 + model x500_budget (2D LiDAR + depth camera, no 3D LiDAR) =="
AF=~/PX4-Autopilot/ROMFS/px4fmu_common/init.d-posix/airframes
cp "$M7/px4/airframes/4095_gz_x500_budget" $AF/
rm -rf $GZ/models/x500_budget
cp -r "$M7/px4/models/x500_budget" $GZ/models/
grep -q 4095_gz_x500_budget $AF/CMakeLists.txt || \
  sed -i 's/^\(\s*\)4097_gz_x500_lidar_3d_ev$/&\n\14095_gz_x500_budget/' $AF/CMakeLists.txt
if ! grep -q 4095_gz_x500_budget $AF/CMakeLists.txt; then
  echo "!! Could not add 4095 to $AF/CMakeLists.txt. Send Claude a photo of: grep -n 409 $AF/CMakeLists.txt"
  exec bash
fi
echo "== world with victims (wide doors) + victim models =="
cp "$AUTO/code/m0_setup/building.sdf" $GZ/worlds/building.sdf
rm -f $GZ/worlds/building_victims.sdf
python3 "$M3/slam_drone_m3/tools/make_victims_world.py" $GZ/worlds/building.sdf || { echo "!! world failed: send Claude a photo"; exec bash; }
for m in victim_lying victim_sitting; do rm -rf $GZ/models/$m; cp -r "$M3/slam_drone_m3/models/$m" $GZ/models/; done
echo "== copying latest code + M7 RViz layout, building =="
rm -rf ~/slam_drone/src/drone_explore ~/slam_drone/src/slam_drone_m3 ~/slam_drone/src/drone_search \
       ~/slam_drone/src/drone_vslam ~/slam_drone/src/drone_budget
cp -r "$AUTO/code/m2b_exploration/drone_explore" ~/slam_drone/src/
cp -r "$M3/slam_drone_m3" ~/slam_drone/src/
cp -r "$M4/drone_search" ~/slam_drone/src/
cp -r "$AUTO/code/m3_visual_slam/drone_vslam" ~/slam_drone/src/
cp -r "$M7/drone_budget" ~/slam_drone/src/
R="$M7/demo/m7.rviz"
cp "$R" ~/slam_drone/src/slam_drone/config/m1.rviz
cp "$R" ~/slam_drone/install/slam_drone/share/slam_drone/config/m1.rviz 2>/dev/null
cd ~/slam_drone && colcon build --symlink-install \
  --packages-select drone_explore slam_drone_m3 drone_search drone_vslam drone_budget \
  --allow-overriding drone_explore slam_drone_m3 drone_search drone_vslam drone_budget \
  || { echo "!! BUILD FAILED: send Claude a photo of the lines above"; exec bash; }
source install/setup.bash
ros2 pkg list | grep -q '^drone_budget$' || { echo "!! drone_budget not built: send Claude a photo"; exec bash; }
(cd src/drone_budget && python3 -m pytest -q test 2>&1 | tail -2)
mkdir -p "$OUT" ~/slam_drone/maps; rm -f ~/slam_drone/maps/victims.csv ~/slam_drone/maps/search_route.*
touch /tmp/m7_build_done
echo "== starting PX4 + Gazebo: budget drone in building_victims (GPS off) =="
cd ~/PX4-Autopilot
if [ "$1" = "gui" ]; then
  PX4_GZ_WORLD=building_victims make px4_sitl gz_x500_budget
else
  HEADLESS=1 PX4_GZ_WORLD=building_victims make px4_sitl gz_x500_budget
fi
exec bash
