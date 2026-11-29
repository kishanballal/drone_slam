#!/bin/bash
# Tab 2 (M8): M2b stack (slam_toolbox, EKF2 feed, Nav2, RViz) on the camera-only base:
# /scan from the depth camera, position from the flow sensor. No LiDAR, no rf2o.
echo "== waiting for setup/build + Gazebo (first run: PX4 rebuild takes a few minutes) =="
sleep 5
until [ -f /tmp/m8_build_done ]; do sleep 2; done
source "$(dirname "$0")/env.sh"
until gz topic -l 2>/dev/null | grep -q '/m8/flow_truth$'; do sleep 2; done
echo "== Gazebo up, giving PX4 20 s to get ready =="
sleep 20
ros2 launch drone_explore m2b.launch.py base_pkg:=drone_camonly base_launch:=m8_base.launch.py \
  slam_params:=$HOME/slam_drone/m8_slam.yaml 2>&1 | tee /tmp/m8_stack.log | grep --line-buffered -v -E "no_lidar|rf2o"
exec bash
