#!/bin/bash
# Tab 2 (M6): the M2b stack (GPS-off LiDAR SLAM, Nav2, RViz) with the M6 bridge (height can change)
echo "== waiting for setup/build + Gazebo (first run: PX4 rebuild takes a few minutes) =="
sleep 5
until [ -f /tmp/m6_build_done ]; do sleep 2; done
source "$(dirname "$0")/env.sh"
until gz topic -l 2>/dev/null | grep -q '/scan$'; do sleep 2; done
echo "== Gazebo up, giving PX4 20 s to get ready =="
sleep 20
# 2D-scan filter: beams that hit only a low ceiling's edge are removed (/scan_raw -> /scan)
# OFF by default since run 5: the drone wandered behind the stairs (beams there were removed)
# and got stuck. Turn on with:  M6_SCAN_FILTER=1 ./tab2_stack.sh
SCAN_ARG=""
if [ "${M6_SCAN_FILTER:-0}" = "1" ] && [ -f /tmp/m6_scan_out_ok ]; then
  ros2 run drone_floors scan_filter --ros-args -p use_sim_time:=true 2>&1 | tee "$OUT/m6_scan_filter.log" | \
    grep --line-buffered -E "SCAN FILTER|ready" &
  SCAN_ARG="scan_out:=/scan_raw"
  # laser odometry (rf2o) keeps reading the raw scan: the filter only feeds the 2D map and Nav2
  [ -f /tmp/m6_rf2o_raw_ok ] && SCAN_ARG="$SCAN_ARG rf2o_scan:=/scan_raw"
else
  echo "== 2D scan used as is (scan filter off) =="
fi
ros2 launch drone_explore m2b.launch.py bridge_pkg:=drone_floors bridge_exe:=height_bridge \
  $SCAN_ARG 2>&1 | \
  grep --line-buffered -v rf2o
exec bash
