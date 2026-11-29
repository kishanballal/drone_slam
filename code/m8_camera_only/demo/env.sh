# shared environment for the M8 demo scripts (Build D camera-only drone)
export GALLIUM_DRIVER=d3d12
export MESA_D3D12_DEFAULT_ADAPTER_NAME=NVIDIA
source /opt/ros/jazzy/setup.bash
source ~/ws_px4/install/setup.bash
[ -f ~/slam_drone/install/setup.bash ] && source ~/slam_drone/install/setup.bash
AUTO=/mnt/c/Users/kisha/PROJECTS/automotive
M3=$AUTO/code/m3_victims
M4=$AUTO/code/m4_search_route
M7=$AUTO/code/m7_budget_drone
M8=$AUTO/code/m8_camera_only
OUT=$AUTO/media/m8
