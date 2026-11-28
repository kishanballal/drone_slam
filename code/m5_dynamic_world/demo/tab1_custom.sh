#!/bin/bash
# Tab 1 (custom world): turn SOMEONE ELSE'S Gazebo world/model file into a PX4 world, copy code,
# build, start PX4 + Gazebo with the drone at the chosen start spot (GPS off).
# Args (any order): WORLD_FILE  "x,y" start spot  "x,y,lying/x,y,sitting" victims  gui
source "$(dirname "$0")/env.sh"
rm -f /tmp/m5_build_done /tmp/m5_custom.env
pkill -f "gz sim"; pkill -x px4; pkill -f "make px4_sitl"; pkill -x MicroXRCEAgent; pkill -x rviz2
pkill -f "ros2 launch"; sleep 2
WORLD_ARG=""; SPAWN="0,0"; VICTIMS=""; GUI=""
for a in "$@"; do
  if [ "$a" = "gui" ]; then GUI=1
  elif [[ "$a" =~ (lying|sitting) ]]; then VICTIMS="$a"
  elif [[ "$a" =~ ^-?[0-9.]+,-?[0-9.]+$ ]]; then SPAWN="$a"
  elif [ -n "$a" ]; then WORLD_ARG="$a"
  fi
done
[ -z "$WORLD_ARG" ] && { echo "!! give a world file: run_custom_world.bat my_world.sdf \"x,y\""; exec bash; }
if [[ "$WORLD_ARG" == *[\\/:]* ]]; then WFILE=$(wslpath -u "$WORLD_ARG" 2>/dev/null || echo "$WORLD_ARG")
else WFILE="$M5/custom_worlds/$WORLD_ARG"; fi
[ -f "$WFILE" ] || { echo "!! world file not found: $WFILE"; exec bash; }
NAME=$(basename "$WFILE"); NAME=${NAME%.*}
GZ=~/PX4-Autopilot/Tools/simulation/gz
echo "== custom world: $NAME  (drone starts at $SPAWN) =="
cp "$AUTO/code/m0_setup/building.sdf" $GZ/worlds/building.sdf
for m in victim_lying victim_sitting; do rm -rf $GZ/models/$m; cp -r "$M3/slam_drone_m3/models/$m" $GZ/models/; done
MODELS="$(dirname "$WFILE")/models"
python3 "$M5/drone_dynamic/tools/prepare_custom_world.py" "$WFILE" $GZ/worlds --spawn "$SPAWN" \
  --victims "$VICTIMS" --models "$MODELS" \
  --params-in "$M5/drone_dynamic/config/m5_params.yaml" --params-out /tmp/custom_params.yaml \
  || { echo "!! world conversion failed: send Claude a photo"; exec bash; }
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
R="$AUTO/code/m4_search_route/demo/m4.rviz"
cp "$R" ~/slam_drone/src/slam_drone/config/m1.rviz
cp "$R" ~/slam_drone/install/slam_drone/share/slam_drone/config/m1.rviz 2>/dev/null
cd ~/slam_drone && colcon build --symlink-install --packages-select $PKGS \
  --allow-overriding $PKGS || { echo "!! BUILD FAILED: send Claude a photo of the lines above"; exec bash; }
source install/setup.bash
(cd src/drone_dynamic && python3 -m pytest -q test 2>&1 | tail -1)
NV=$(python3 -c "import sys; print(len([p for p in sys.argv[1].replace(';','/').split('/') if p.strip()]))" "$VICTIMS")
OUT_DIR="$AUTO/media/custom/$NAME"
mkdir -p "$OUT_DIR" ~/slam_drone/maps; rm -f ~/slam_drone/maps/victims.csv ~/slam_drone/maps/search_route.*
cat > /tmp/m5_custom.env <<ENV
CUSTOM=1
WORLD_LABEL="$NAME"
OUT="$OUT_DIR"
EXPLORE_CAP=480
N_VICTIMS=$NV
N_PEOPLE=0
MAP_NAME=custom_$NAME
LAUNCH_ARGS="world:=custom_site people:=false params:=/tmp/custom_params.yaml"
ENV
touch /tmp/m5_build_done
echo "== starting PX4 + Gazebo in $NAME (GPS off) =="
cd ~/PX4-Autopilot
export PX4_GZ_MODEL_POSE="${SPAWN},0.1,0,0,0"
if [ -n "$GUI" ]; then
  PX4_GZ_WORLD=custom_site make px4_sitl gz_x500_lidar_3d_ev
else
  HEADLESS=1 PX4_GZ_WORLD=custom_site make px4_sitl gz_x500_lidar_3d_ev
fi
exec bash
