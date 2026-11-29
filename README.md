# SLAM Drone: GPS-denied indoor search and rescue (simulation)

A simulated PX4 x500 drone enters an unknown building with **no GPS, no prior map and no remote pilot**,
maps it with LiDAR SLAM, explores it on its own and marks where the victims are.

Team: Kishan Ballal (PX4 side), Yathivandith JP (perception). ECE, B section.
Stack: Ubuntu 24.04 (WSL2) · ROS 2 Jazzy · Gazebo Harmonic · PX4 v1.17 SITL · Micro-XRCE-DDS · slam_toolbox · rf2o · Nav2 · explore_lite · RTAB-Map.

## Milestones (all complete)
| Milestone | What it shows | Code | One-click demo |
|---|---|---|---|
| M0 | Indoor world (rooms, corridor loop) + x500 with 2D and 3D LiDAR | `code/m0_setup` | — |
| M1 | PX4 offboard waypoint flight, slam_toolbox 2D map + 3D LiDAR map growing live | `code/m1_slam`, `code/m1_waypoints` | `code/m1_slam/demo/run_m1_demo.bat` |
| M2a | GPS off: rf2o laser odometry fed into PX4 EKF2 as external vision | `code/m2a_gps_denied` | (used by M2b/M2c/M3) |
| M2b | Autonomous exploration with Nav2 + explore_lite, GPS off | `code/m2b_exploration` | `code/m2b_exploration/demo/run_m2b_demo.bat` |
| M2c | Cost-based planner (distance + collision risk + battery + path complexity), moving people, live re-planning | `code/m2c_cost_planning` | `code/m2c_cost_planning/demo/run_m2c_demo.bat` |
| M3v | Camera visual SLAM (RTAB-Map RGB-D) with a memory guard | `code/m3_visual_slam` | `code/m3_visual_slam/demo/run_m3v_demo.bat` |
| M3 | Search and rescue: explore, build a 3D LiDAR map, detect victims (lying / sitting), drop pins on the map | `code/m3_victims` | `code/m3_victims/demo/run_m3_demo.bat gui` |
| M4 | The drone plans its own search route from its map: splits it into rooms, picks the fewest stops that see the unseen floor, visits each once in the shortest order (TSP) | `code/m4_search_route` | `code/m4_search_route/demo/run_m4_demo.bat gui` |
| M5 | New rescue-site building with 3 walking people + 5 still victims: people tracked live and kept out of the 3D map, own search route, victims pinned | `code/m5_dynamic_world` | `code/m5_dynamic_world/demo/run_m5_demo.bat gui` |
| M6 | Two-floor building: flight height changes by itself (low ceiling, rubble), finds the stairs, climbs them, maps floor 2, 6 victims on both floors | `code/m6_multi_floor` | `code/m6_multi_floor/demo/run_m6_demo.bat` |
| M7 | Build C budget drone (about ₹1.31 lakh): LD19-class 2D LiDAR + OAK-D Lite-class depth camera, **no 3D LiDAR**; the depth camera makes the 3D map and finds victims, Raspberry Pi 5 rates | `code/m7_budget_drone` | `code/m7_budget_drone/demo/run_m7_demo.bat` |
| M8 | Build D camera-only drone (about ₹60k): depth camera + optical-flow sensor, **no LiDAR at all**; the camera makes the 2D scan, the 2D map, the 3D map and finds victims; position from the flow sensor | `code/m8_camera_only` | `code/m8_camera_only/demo/run_m8_demo.bat` |
| M5+ | Bring-your-own building: give it any Gazebo world file + a start spot, the drone explores, maps, plans its route and pins victims there | `code/m5_dynamic_world` | `code/m5_dynamic_world/demo/run_custom_world.bat sample_office.sdf "4,4" ... gui` |

## M3 result (final run, Nov 23, 2026)
4 victims hidden in the building (2 lying, 2 sitting). GPS off, no prior map.

| Victim | Type | Found at (m) | Error |
|---|---|---|---|
| 1 | lying | (3.06, -4.38) | 0.13 m |
| 2 | lying | (8.55, 5.44) | 0.08 m |
| 3 | sitting | (-2.97, 6.52) | 0.08 m |
| 4 | sitting | (-7.91, -6.34) | 0.19 m |

All 4 found. One extra false pin appeared 1.2 m from victim 3 (a duplicate from map drift); known limitation.
Files: `media/m3/` (victims.csv, 2D map, 3D map `.ply`, run log, video frames).

How it works: the 3D LiDAR cloud is placed in the SLAM map using x/y/yaw from slam_toolbox and height + roll/pitch
from PX4, each scan is snapped so the floor is at z = 0, points go into a 0.1 m voxel map, and low person-sized
clusters away from walls are classified as lying or sitting (furniture is rejected by its flat top).
A victim is only pinned after it is seen in 4 map updates in a row.

## M4 result (Nov 27, 2026): self-planned search route
Same building, drone and victims as M3, GPS off. The 9 hand-written M3 tour stops are replaced by a route the
drone plans itself from the map it built (see `code/m4_search_route/README.md`).

| | M4 |
|---|---|
| Areas found in the map | 3 (two rooms + corridor loop) |
| Floor already seen while exploring | 91% |
| Search stops chosen | 2 (one per room the corridor flight could not see into) |
| Route length | 35.3 m, vs 59.9 m for the old 9-stop tour from the same start (41% shorter) |
| Mission time | exploration 126 s + search route 124 s = 250 s |
| Victims | all 4 found, 0.05-0.18 m error, no false pins |

Files: `media/m4/` (route plan, victims.csv, 2D + 3D maps, logs, video frames).

## M5 result (Nov 29, 2026): new building with walking people
New 24 x 18 m `rescue_site` world (6 rooms + corridor), 3 people walking the whole time, 5 still victims, GPS off.

| | M5 |
|---|---|
| Victims | all 5 found, 0.07-0.45 m error, no false pins |
| Walking people | tracked live in the 2D scan (id + speed), 1.8 M of their points kept out of the 3D map |
| Search route | 6 areas found, 7 stops planned by the drone itself, all reached (72 m) |
| Mission time | exploration 305 s + search route 249 s = 554 s |

Files: `media/m5/` (victims.csv, route plan, 2D + 3D maps, run log, video frames).

## Custom world result (Nov 29, 2026): a building the drone has never seen
`run_custom_world.bat` takes anyone's Gazebo world file, keeps their building and swaps in our PX4 physics,
sun and ground. Tested on `sample_office.sdf` (L-shaped office, 6 rooms, 20 x 18 m, start spot 4,4, GPS off).

| | Custom world |
|---|---|
| Victims | all 4 found, 0.04-0.32 m error, no false pins |
| Search route | 6 areas found, 3 stops planned by the drone itself, all reached (39 m) |
| Mission time | exploration 265 s + search route 132 s = 397 s |

Files: `media/custom/sample_office/` (victims.csv, route plan, 2D + 3D maps, run log, RViz screenshot).

## M6 result (Nov 29, 2026): two floors and stairs
16 x 12 m two-storey `two_floor_site`: a 1.9 m dropped ceiling and a 1.1 m rubble pile on floor 1, a straight stair under
an opening in the slab, 3 victims per floor, GPS off.

| | M6 |
|---|---|
| Victims | all 6 found (3 per floor), 0.08-0.39 m error, no false pins |
| Flight height | 1.25 m under the low ceiling, higher over the rubble, 1.5 m elsewhere, chosen from the 3D map |
| Stairs | found in the 3D map, climbed in 68 s, new 2D map on floor 2 |
| Search routes | floor 1: 2/2 stops, floor 2: 4/4 stops, both back home |
| Mission time | 480 s |

Files: `media/m6/`.

## M7 and M8 results (Nov 29, 2026): cheaper hardware, same mission
Same building and 4 victims as M3/M4, GPS off, self-planned search route. These test whether the low-cost
builds from the hardware design can still do the job.

| | M4: 3D LiDAR | M7: Build C, 2D LiDAR + depth camera | M8: Build D, camera + flow sensor only |
|---|---|---|---|
| Victims | 4/4, 0.05-0.18 m | 4/4, 0.15-0.27 m | 4/4, 0.12-0.25 m, plus 1 false pin |
| Exploration | 126 s | 242 s | 365 s (hit the 6 min limit) |
| Search route | 124 s | 392 s, 13 stops, one slow turn at each | 402 s, 13/13 stops, 58 m |
| Total mission | 250 s | 634 s (about 50 % of the 21 min battery) | 778 s (about 58 % of the 22 min battery) |

The depth camera only looks ahead (73°), so the route visits every room and the drone turns once at each stop.
In M8 the camera also replaces the LiDAR: points at flight height become a 69°, 5 m scan, and a small
odometry mapper (`cam_mapper`) builds the 2D map from it. slam_toolbox kept dropping the camera scans, so it is
not used for mapping there. Position comes from a simulated MTF-01 flow sensor (1.5 % scale error, noise,
heading drift); it drifted 0.24 m over the whole flight. Files: `media/m7/`, `media/m8/`.

## Videos
Demo videos are larger than GitHub's 100 MB limit, so they are attached to the GitHub Releases of this repo.
Locally they are in `media/videos_final/` (one per milestone) and `media/crash_lessons/` (two failed runs that
taught us something: the M2c crash at the end, and M6 run 2 landing into the stairwell).

## Run it
Each milestone folder has a `GUIDE.md` or `demo/` folder. The `.bat` files open Windows Terminal tabs in WSL,
copy the code into `~/slam_drone`, build, start PX4 + Gazebo and run the demo end to end.
