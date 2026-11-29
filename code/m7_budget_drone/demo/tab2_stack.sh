#!/bin/bash
# Tab 2 (M7): the unchanged M2b stack (GPS-off 2D LiDAR SLAM, rf2o -> EKF2, Nav2, RViz).
# The budget drone has no 3D LiDAR, so its frame is given as a placeholder.
echo "== waiting for setup/build + Gazebo (first run: PX4 rebuild takes a few minutes) =="
sleep 5
until [ -f /tmp/m7_build_done ]; do sleep 2; done
source "$(dirname "$0")/env.sh"
until gz topic -l 2>/dev/null | grep -q '/scan$'; do sleep 2; done
echo "== Gazebo up, giving PX4 20 s to get ready =="
sleep 20
ros2 launch drone_explore m2b.launch.py cloud_frame:=no_lidar_3d scan_frame:=lidar_2d_link 2>&1 | \
  grep --line-buffered -v rf2o
exec bash
