# M8: Build D camera-only drone in simulation

Build D from the hardware design (about ₹59,500, 1.37 kg, about 22 min flight):
Kakute H7, Raspberry Pi 4, OAK-D Lite depth camera and MTF-01 optical flow + ToF sensor.
It has **no LiDAR at all**, so the camera has to do every job the LiDARs did.

| Job | M7 (Build C) | M8 (Build D) |
|---|---|---|
| 2D map, obstacles for Nav2 | LD19 2D LiDAR, 360°, 12 m | depth camera -> `/scan` (69° wide, 5 m), `depth_to_scan` |
| Position for EKF2 (GPS off) | rf2o laser odometry | MTF-01 flow sensor -> `flow_odom` -> same `laser_odom_to_px4` |
| 3D map + victims | depth camera | the same depth camera (M7 nodes) |
| Search route | every room, turn at each stop | same, plus one turn before exploring |

How the camera becomes a scan: each depth frame is turned into 3D points and levelled with
PX4's roll and pitch. Only the points from 0.4 m below to 0.5 m above the drone are kept,
never the floor. The nearest point in each 0.5° slice becomes that beam's range.
SLAM uses `max_laser_range 5.0` (copy of the M1 file) so it does not mark free space it never saw.

The flow sensor model: Gazebo has no cheap optical flow sensor, so the model reports its true
motion and `flow_odom` adds the errors of a real MTF-01. These are a 1.5 % speed scale error,
0.05 m/s noise per sample, and heading drift that the compass pulls back. The position therefore
drifts as on hardware, and slam_toolbox corrects it with the camera scan. Tab 2 logs `FLOW DRIFT`.

Not simulated: the 330 mm frame (the flight dynamics are still the x500's) and the ToF height
(the barometer is used, as in M2a).

## Run
```
wsl --shutdown
cd C:\Users\kisha\PROJECTS\automotive\code\m8_camera_only\demo
run_m8_demo.bat
```
Results land in `media\m8`.

Small shared changes, with defaults that keep M1-M7 the same:
* `m1.launch.py` takes `slam_params:=` (patched by `tools/patch_m1_slam_params.py`).
* M7 `budget.launch.py` takes `camera:=false`.
