#!/bin/bash
# Tab 1 (M8): camera-only drone (Build D) airframe + model, victims world (same as M3/M4/M7),
# copy latest code, build, start PX4 + Gazebo (GPS off). First run: PX4 rebuild (a few minutes).
source "$(dirname "$0")/env.sh"
rm -f /tmp/m8_build_done
pkill -f "gz sim"; pkill -x px4; pkill -f "make px4_sitl"; pkill -x MicroXRCEAgent; pkill -x rviz2
pkill -f "ros2 launch"; pkill -f parameter_bridge; sleep 2
GZ=~/PX4-Autopilot/Tools/simulation/gz
echo "== camera-only drone: airframe 4094 + model x500_camonly (depth camera + flow sensor, NO LiDAR) =="
AF=~/PX4-Autopilot/ROMFS/px4fmu_common/init.d-posix/airframes
cp "$M8/px4/airframes/4094_gz_x500_camonly" $AF/
rm -rf $GZ/models/x500_camonly
cp -r "$M8/px4/models/x500_camonly" $GZ/models/
grep -q 4094_gz_x500_camonly $AF/CMakeLists.txt || \
  sed -i 's/^\(\s*\)4097_gz_x500_lidar_3d_ev$/&\n\14094_gz_x500_camonly/' $AF/CMakeLists.txt
if ! grep -q 4094_gz_x500_camonly $AF/CMakeLists.txt; then
  echo "!! Could not add 4094 to $AF/CMakeLists.txt. Send Claude a photo of: grep -n 409 $AF/CMakeLists.txt"
  exec bash
fi
echo "== world with victims (wide doors) + victim models =="
cp "$AUTO/code/m0_setup/building.sdf" $GZ/worlds/building.sdf
rm -f $GZ/worlds/building_victims.sdf
python3 "$M3/slam_drone_m3/tools/make_victims_world.py" $GZ/worlds/building.sdf || { echo "!! world failed: send Claude a photo"; exec bash; }
for m in victim_lying victim_sitting; do rm -rf $GZ/models/$m; cp -r "$M3/slam_drone_m3/models/$m" $GZ/models/; done
echo "== m1.launch.py: allow another SLAM params file (default unchanged) =="
python3 "$M8/drone_camonly/tools/patch_m1_slam_params.py" ~/slam_drone/src/slam_drone/launch/m1.launch.py || exec bash
# slam_toolbox dropped the camera scans (runs 1-4); cam_mapper makes /map instead.
# m1.launch.py still starts slam_toolbox, so point it at a topic and frames nobody uses.
sed -e 's#^\(\s*scan_topic:\s*\).*#\1/m8_slam_unused_scan#' \
    -e 's#^\(\s*odom_frame:\s*\).*#\1slam_unused_odom#' \
    -e 's#^\(\s*map_frame:\s*\).*#\1slam_unused_map#' \
    -e 's#^\(\s*base_frame:\s*\).*#\1slam_unused_base#' \
    ~/slam_drone/src/slam_drone/config/slam_toolbox_m1.yaml > ~/slam_drone/m8_slam.yaml
grep -q "m8_slam_unused_scan" ~/slam_drone/m8_slam.yaml && grep -q "slam_unused_map" ~/slam_drone/m8_slam.yaml || \
  { echo "!! could not make m8_slam.yaml: send Claude a photo"; exec bash; }
echo "== copying latest code + RViz layout, building =="
rm -rf ~/slam_drone/src/drone_explore ~/slam_drone/src/slam_drone_m3 ~/slam_drone/src/drone_search \
       ~/slam_drone/src/drone_vslam ~/slam_drone/src/drone_budget ~/slam_drone/src/drone_camonly
cp -r "$AUTO/code/m2b_exploration/drone_explore" ~/slam_drone/src/
cp -r "$M3/slam_drone_m3" ~/slam_drone/src/
cp -r "$M4/drone_search" ~/slam_drone/src/
cp -r "$AUTO/code/m3_visual_slam/drone_vslam" ~/slam_drone/src/
cp -r "$AUTO/code/m7_budget_drone/drone_budget" ~/slam_drone/src/
cp -r "$M8/drone_camonly" ~/slam_drone/src/
R="$AUTO/code/m7_budget_drone/demo/m7.rviz"
cp "$R" ~/slam_drone/src/slam_drone/config/m1.rviz
cp "$R" ~/slam_drone/install/slam_drone/share/slam_drone/config/m1.rviz 2>/dev/null
cd ~/slam_drone && colcon build --symlink-install \
  --packages-select slam_drone drone_explore slam_drone_m3 drone_search drone_vslam drone_budget drone_camonly \
  --allow-overriding slam_drone drone_explore slam_drone_m3 drone_search drone_vslam drone_budget drone_camonly \
  || { echo "!! BUILD FAILED: send Claude a photo of the lines above"; exec bash; }
source install/setup.bash
ros2 pkg list | grep -q '^drone_camonly$' || { echo "!! drone_camonly not built: send Claude a photo"; exec bash; }
(cd src/drone_camonly && python3 -m pytest -q test 2>&1 | tail -2)
mkdir -p "$OUT" ~/slam_drone/maps; rm -f ~/slam_drone/maps/victims.csv ~/slam_drone/maps/search_route.*
touch /tmp/m8_build_done
echo "== starting PX4 + Gazebo: camera-only drone in building_victims (GPS off) =="
cd ~/PX4-Autopilot
if [ "$1" = "gui" ]; then
  PX4_GZ_WORLD=building_victims make px4_sitl gz_x500_camonly
else
  HEADLESS=1 PX4_GZ_WORLD=building_victims make px4_sitl gz_x500_camonly
fi
exec bash
