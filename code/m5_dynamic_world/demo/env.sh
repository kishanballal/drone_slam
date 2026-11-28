# shared environment for the M5 demo scripts
export GALLIUM_DRIVER=d3d12
export MESA_D3D12_DEFAULT_ADAPTER_NAME=NVIDIA
source /opt/ros/jazzy/setup.bash
source ~/ws_px4/install/setup.bash
[ -f ~/slam_drone/install/setup.bash ] && source ~/slam_drone/install/setup.bash
AUTO=/mnt/c/Users/kisha/PROJECTS/automotive
M3=$AUTO/code/m3_victims
M4=$AUTO/code/m4_search_route
OUT=$AUTO/media/m5
M5=$AUTO/code/m5_dynamic_world
# set by tab1_custom.sh when the drone flies in someone else's world (removed by tab1_px4.sh)
[ -f /tmp/m5_custom.env ] && source /tmp/m5_custom.env
