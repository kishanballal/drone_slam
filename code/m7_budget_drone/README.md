# M7: Build C budget drone in simulation

Build C from the hardware design (about ₹1.31 lakh, 2.07 kg, about 21 min flight):
Pixhawk 6C Mini, Raspberry Pi 5 running ROS 2 Jazzy, LD19 2D LiDAR and OAK-D Lite depth camera.
It has **no 3D LiDAR**. This milestone checks whether the same mission (GPS off, explore,
plan its own search route, find the 4 victims) still works with the cheaper sensors.

| | M4 (Build A sensors) | M7 (Build C sensors) |
|---|---|---|
| 2D map / odometry | 2D LiDAR -> slam_toolbox + rf2o -> EKF2 | LD19-like 2D LiDAR (450 pts, 12 m, ±1 cm), same nodes |
| 3D map + victims | 3D LiDAR, 360° | depth camera 73° wide, tilted 20° down, 320x240 @ 5 Hz, stereo noise |
| Search route | stops cover floor not seen while exploring, 5 m view | every room (camera only looked ahead), 4 m view, one slow turn per stop |
| Computer | desktop rates | Pi 5 rates: 2.5 Hz clouds, 4800 points each |

The flow and ToF sensor (MTF-01) is not simulated. It only steadies height hold.

## Run
```
wsl --shutdown
cd C:\Users\kisha\PROJECTS\automotive\code\m7_budget_drone\demo
run_m7_demo.bat
```
Results land in `media\m7` (victims.csv, search_route.png, 3D map .ply, times, camera memory log).

## What is new
* `px4/models/x500_budget`: stock x500 + LD19-like gpu_lidar + OAK-D Lite-like rgbd camera.
* `px4/airframes/4095_gz_x500_budget`: same as 4097 (GPS off, EKF2 uses rf2o).
* `drone_budget/depth_to_cloud`: depth image -> point cloud with stereo noise (σ = 0.5 cm + 0.3 cm·z²).
  The unchanged M3 height map and victim detector read it on `/camera/points`.
* M4 search route: new parameters `spin_at_stop`, `spin_rate` and `explore_counts_as_seen`.
  Their defaults keep M4 and M6 exactly as before.
* The M3v `camera_guard` runs the camera bridge only while Gazebo memory is safe.
