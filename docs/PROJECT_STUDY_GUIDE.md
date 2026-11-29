# SLAM Drone for GPS-Denied Indoor Search and Rescue: Study Guide

Kishan Ballal and Yathivandith JP (ECE, B section). Use this to explain the project in the viva, the presentation and the report.

---

## 1. The project in one minute (memorise this)

> "We built a simulated quadcopter that flies into an unknown building **with no GPS, no map and no pilot**, maps it on its own and plans safe, energy-aware paths around people who move. It uses a 2D LiDAR to build a map (**SLAM**) and to estimate its own motion (**laser odometry**). That motion estimate is fed into the flight controller's **Kalman filter** in place of GPS. **Nav2** plans and follows paths, and **frontier exploration** decides where to go next. A custom **cost planner** weighs distance, collision risk, battery energy and path complexity, and replans in real time around moving obstacles. A small camera adds a coloured **3D visual SLAM** map, protected by a memory guard. The final layer marks **victims** on the map."

Five keywords to always say: **GPS-denied, SLAM, sensor fusion (EKF2), autonomous exploration, cost-aware replanning.**

---

## 2. System architecture

```
                    ┌──────────────────────────── GAZEBO HARMONIC (simulated world) ───────────────────────────┐
                    │  building.sdf: 4 rooms + corridor loop + pillars, 1.8 m doors, walkers (moving people)    │
                    │  x500 quadcopter: 4 motors, IMU, baro, mag, 2D LiDAR, 3D LiDAR, (M3v) small RGB-D camera  │
                    └───────┬───────────────────────────────┬───────────────────────────────────────────────────┘
                            │ motor / IMU / baro / mag       │ /scan, /lidar_3d/points, camera   (ros_gz_bridge)
                            ▼                                ▼
   ┌───────────── PX4 v1.17 AUTOPILOT (SITL) ─────────────┐   ┌──────────────────── ROS 2 JAZZY ─────────────────────────────┐
   │ EKF2 (state estimator) ◄── external vision odometry ─┼───┤ laser_odom_to_px4  ◄── rf2o laser odometry ◄── /scan       │
   │ Position → velocity → attitude → rate controllers    │   │ slam_toolbox (2D map /map) ◄── /scan + odom TF             │
   │ Mixer → 4 motor commands                             │   │ Nav2: costmaps, cost_planner (A*), RPP controller, BT      │
   │ Offboard mode: obeys setpoints from ROS 2            │◄──┤ cmd_vel_bridge (Nav2 /cmd_vel → PX4 velocity setpoints)    │
   └───────────────────────▲──────────────────────────────┘   │ explore_lite (frontier exploration → goals for Nav2)       │
                           │  uXRCE-DDS (Micro XRCE-DDS Agent) │ dynamic_tracker (moving people from /scan)                 │
                           └───────────────────────────────────┤ RTAB-Map (camera 3D map) + camera_guard (memory)          │
                                                               │ height_map_node (3D voxel map) + victim_detector           │
                                                               │ RViz2 / Foxglove (visualisation)                           │
                                                               └────────────────────────────────────────────────────────────┘
```

**Key idea:** PX4 does the fast, safety-critical flying (stabilising and holding position, hundreds of times per second). ROS 2 does the slow, smart part (mapping, planning, deciding), a few to tens of times per second. They talk over **uXRCE-DDS**: PX4 publishes `/fmu/out/...` topics and listens on `/fmu/in/...` topics.

### Data flow in one loop (the GPS-denied version)

1. The 2D LiDAR spins and produces `/scan`: 360° ranges to walls.
2. **rf2o** compares consecutive scans and works out how far the drone moved, giving `/odom_raw`.
3. **laser_odom_to_px4** removes jumps, converts ENU to NED, and sends it to PX4 as `/fmu/in/vehicle_visual_odometry`.
4. **EKF2** fuses that with the IMU, barometer and magnetometer to get the drone's position **without GPS**.
5. **slam_toolbox** uses scans and odometry to build the 2D occupancy map `/map` and to correct drift (loop closure).
6. **explore_lite** finds frontiers on `/map` and sends the best one as a goal to Nav2.
7. **cost_planner** computes the cheapest path (distance, risk, battery, complexity) on the costmap, and recomputes it twice a second.
8. **RPP controller** turns the path into `/cmd_vel`. **cmd_vel_bridge** converts that to PX4 offboard velocity setpoints at a fixed 1.5 m altitude.
9. PX4 flies the motors. The drone moves, the LiDAR sees new space, and the loop repeats until no frontiers are left. Then it returns home and lands.

---

## 3. Milestone by milestone: what, why, how, proof

### M0: Environment, world and drone model
- **What:** Win11 + WSL2 Ubuntu 24.04, ROS 2 Jazzy, Gazebo Harmonic, PX4 v1.17, XRCE agent, px4_msgs. Custom drone model **x500_lidar_3d** (2D + 3D LiDAR, airframe 4098) and indoor world **building.sdf** (rooms, corridor loop, pillars).
- **Why:** everything after this depends on a working sim. The corridor *loop* is deliberate, because SLAM needs a loop to show loop closure.
- **Key decisions:** Gazebo runs **headless** (the GUI dropped the real-time factor to about 45%). No cameras at first, because Gazebo cameras leak memory under WSL.
- **Launch:** `PX4_GZ_WORLD=building make px4_sitl gz_x500_lidar_3d`

### M1: SLAM map plus waypoint flight (GPS still on)
- **What:** a ROS 2 node sends **offboard setpoints** to fly a waypoint loop while **slam_toolbox** builds the 2D map live. A 3D height-coloured map comes from the 3D LiDAR (`map3d:=true`).
- **How offboard works:** PX4 only enters offboard mode if it gets a steady stream of `OffboardControlMode` plus `TrajectorySetpoint` messages (at least 2 Hz). The node streams them, switches mode, arms, climbs, and flies the waypoints.
- **Bug we fixed:** PX4's heading was **about 6° off** from Gazebo's world axes, so the map and loop were rotated. The waypoint node corrects the yaw offset.
- **Frames:** PX4 uses **NED/FRD** (North-East-Down, Forward-Right-Down). ROS uses **ENU/FLU** (East-North-Up, Forward-Left-Up). The `odom_tf` node converts between them. *This conversion is a classic viva question.*
- **Proof:** 6/6 waypoints, landed, map saved (`media\m1_map`), videos `M1_demo_rviz/gazebo_2026-11-04.mp4`, git tag `m1`.

### M2a: GPS-denied flight (the core contribution)
- **What:** GPS fully off (`SYS_HAS_GPS 0`, `SIM_GPS_USED 0`, `EKF2_GPS_CTRL 0`, and height reference set to baro `EKF2_HGT_REF 0`). LiDAR odometry replaces it.
- **How:** `rf2o` laser odometry → our `laser_odom_to_px4.py` → PX4 EKF2 **external vision (EV)** input. New airframe 4097 (`x500_lidar_3d_ev`).
- **Problems found and fixed (great viva material, because it shows real debugging):**
  1. PX4 rejects an EV message if any of x, y, z is NaN. rf2o is 2D, so we send z = 0 with a huge variance (100), meaning "don't trust this axis".
  2. rf2o only fills forward velocity, so we compute velocity by differencing positions.
  3. **rf2o jumped about 1.5 m at takeoff** (motor vibration and the scan changing as the drone tilted). That corrupted EKF2 and the drone tipped over. **Fix:** a jump filter that rejects motion faster than the drone can physically fly (>2.5 m/s or >2.5 rad/s) and absorbs it into an offset.
  4. We confirmed rf2o's yaw matched PX4 within 2 to 6° using a GPS-on bench test (`odom_compare.py`) before trusting it.
- **Proof:** Nov 14, GPS off, 6/6 waypoints, landed, clean map.

### M2b: Autonomous exploration (Nav2 plus explore_lite)
- **What:** no waypoints. The drone decides where to go.
- **How:** **explore_lite** finds **frontiers** (borders between known-free and unknown cells), scores them by size and distance, and sends the best as a Nav2 goal. **Nav2** plans (global costmap plus planner) and follows (**RPP**, Regulated Pure Pursuit controller). **cmd_vel_bridge** is our own node that converts Nav2's ground-robot style `/cmd_vel` into PX4 velocity setpoints, holding altitude at 1.5 m.
- **Why the bridge:** Nav2 was designed for ground robots. Treating the drone as a "holonomic ground robot at fixed height" lets us reuse Nav2 unchanged. Our bridge is the glue.
- **Problems fixed:** crashed in doorways. The real door gaps were only **1.0 m** for a drone about 0.8 m wide, so we widened them to **1.8 m**, and tuned RPP (0.4 m/s, lookahead, slow near obstacles, inflation 0.7 m).
- **Backup:** our own `frontier_explorer` node (plan B) exists too: `explore.launch.py mode:=frontier`.
- **Proof:** `media\videos_final\M2b_exploration_2026-11-14.mp4`. Full map, GPS off, lands by itself. One-click `run_m2b_demo.bat`.

### M2c: Cost-aware planning plus dynamic obstacles (professor requirement)
- **What:** replaced Nav2's shortest-path planner with **our own cost planner**, plus moving "walker" people and a tracker.
- **Cost function (A\* on an 8-connected grid):**

  **J(P) = w_d·D + w_r·R + w_b(soc)·E/e_ref + w_k·K**

  | Term | Meaning | How computed |
  |---|---|---|
  | D | distance | metres of path |
  | R | collision risk | risk (0 to 1) from Nav2's inflation layer, integrated along the path; unknown cells get 0.35 |
  | E | battery energy (Wh) | hover power 180 W × flight time; slower near walls, extra time for each turn (yaw plus braking) |
  | K | path complexity | total heading change (rad) plus a penalty for each turn |
  | w_b(soc) | battery weight | w_b·(1 + 2·(1 − soc)): **at low battery, energy matters up to 3× more** |

  Default weights: w_d 1, w_r 4 (8 in the demo), w_b 1, w_k 0.6. Weighted A\* with ε = 1.2 runs about 5× faster and is at most 20% above optimal. The heuristic (octile distance × cheapest cost per metre) is **admissible**, so with ε = 1 the path is optimal.
- **Real-time replanning:** a custom Nav2 **behaviour tree** (`nav_to_pose_cost.xml`) calls the planner at **2 Hz**. New obstacles in the costmap produce a new path. Logged as `REPLAN #1..3`.
- **Dynamic obstacles:** `dynamic_tracker` freezes the static map, takes LiDAR points that fall in known-free space (not walls), clusters them, and tracks them over time. It reports position and speed (orange cylinders, `#id v m/s` in RViz). Walkers yield when the drone is close.
- **Battery:** read live from PX4 `/fmu/out/battery_status_v1`. The sim battery drains faster (`SIM_BAT_DRAIN 900`) so the effect shows in a short demo.
- **Problems fixed:** paths hugged door jambs, so we added a clearance threshold (about 0.7 m margin). Walkers spawned on top of the drone, so the drone now parks before walkers spawn.
- **Proof:** `M2c_costplanner_replanning_2026-11-14.mp4` (shows REPLANs) and `M2c_final_dynamic_obstacles_2026-11-15.mp4` (tracker, all 7 goals, landed). 11 unit tests pass.

### M3v: Camera visual SLAM with memory guard (professor requirement)
- **What:** a small RGB-D camera (**320×240 at 5 Hz**, airframe 4096) feeding **RTAB-Map**, which builds a coloured 3D map.
- **Why small and slow:** low compute and memory, and it is close to a cheap real camera. Kishan's point: LiDAR is expensive on real hardware, and cameras are cheap.
- **camera_guard:** our node owns the camera bridge and **switches the camera off** if Gazebo's memory grows more than 1.5 GB, exceeds 7 GB, or free RAM drops below 2.5 GB. It logs memory to CSV. *This is resource-aware autonomy.*
- **Camera tour:** the LiDAR finishes exploring before the camera has seen everything, so after 6 minutes of exploring the drone visits 8 room points and spins 360° at each.
- **Honest result:** full 3D map, 566 nodes, consistent. **0 loop closures accepted** (210 rejected) because the walls are plain grey with no visual features. *Say this proudly: you understand why. Visual SLAM needs texture. The map stayed consistent because odometry came from the LiDAR.* Memory went 683 to 1632 MB in 10.5 min, and the guard never tripped.
- **Proof:** `media\videos_final\M3v_camera_vslam_2026-11-15.mp4`, database and logs in `media\m3v`.

### M3: 3D map plus victim detection (finishing this week)
- **What:** `height_map_node` builds a 0.1 m voxel 3D map from the 3D LiDAR. `victim_detector` looks at it **from above as columns**: tall columns are walls or pillars, low clusters not touching walls are candidates. Measured height, length, width (PCA) and top flatness give **lying person** (low and long) or **sitting person** (0.6 to 1.2 m, *not* flat on top, because a head is not flat like a crate). A victim is confirmed only after several consecutive sightings. Victims become pins on the map and are saved to `victims.csv`.
- **Why LiDAR, not YOLO:** YOLO needs a camera stream all the time (memory leak in Gazebo under WSL). Geometric detection runs on data we already have and works in the dark or in smoke. That is a good search-and-rescue argument.
- **World:** `building_victims.sdf` with 4 victims (2 sitting, 2 lying). The 3D LiDAR's downward angle was widened to −30° so lying victims are seen from close range.

---

## 4. Key concepts, explained simply

**SLAM (Simultaneous Localisation and Mapping).** Build a map while working out where you are in it. It is a chicken-and-egg problem: you need a map to localise and a position to map. slam_toolbox solves it as a **pose graph**: nodes are robot poses, edges are scan matches. When the robot returns to a known place (**loop closure**), the graph is optimised and accumulated drift is corrected.

**Occupancy grid.** The 2D map is cells of 5 cm, each holding a value for free (0), occupied (100) or unknown (−1).

**Odometry and drift.** Odometry measures motion step by step. Small errors add up (drift). SLAM's loop closure corrects it.

**rf2o laser odometry.** Matches two consecutive scans to find the rigid motion (x, y, yaw) between them. It needs walls with structure. A long featureless corridor is its weakness.

**EKF (Extended Kalman Filter), PX4's EKF2.** It *predicts* the state using the IMU (fast but drifting), then *corrects* with slower absolute measurements (normally GPS, here our LiDAR odometry). Each source has a variance, and the filter trusts low-variance sources more. That is why we gave z a variance of 100: ignore it, and use the barometer for height. "Extended" means it handles non-linear motion by linearising around the current estimate.

**Frontier exploration.** A frontier is a free cell next to an unknown cell. Going to frontiers means you always see new space. Exploration is done when no reachable frontiers are left.

**Costmap and inflation.** Nav2 grows walls outward by the robot radius (inscribed, value 99) and then adds a decaying cost (inflation) so paths prefer the middle of corridors. Our risk term R comes straight from this.

**A\* search.** Explores grid cells in order of g (cost so far) + h (estimated cost to goal). If h never overestimates (admissible), the first path found is optimal. Weighted A\* (h × ε) is faster but slightly sub-optimal.

**Pure Pursuit / RPP.** Pick a point a lookahead distance ahead on the path and steer toward it. "Regulated" means it slows down near obstacles and in tight turns.

**Behaviour tree.** A tree of actions and conditions that Nav2 runs to navigate (plan, follow, recover). We changed it to call our planner at 2 Hz, which gives replanning.

**Offboard mode.** A PX4 flight mode where an external computer sends setpoints. There is a failsafe: if setpoints stop for about 0.5 s, PX4 leaves offboard and holds or lands.

**uXRCE-DDS.** A lightweight bridge that lets the PX4 microcontroller speak ROS 2 (DDS) through an agent process.

**TF tree.** `map → odom → base_link → lidar`. slam_toolbox publishes map→odom (drift correction), our odometry node publishes odom→base_link, and static transforms place the sensors.

**Visual SLAM (RTAB-Map).** Tracks image features between frames and recognises revisited places by appearance (bag of words). It needs textured surfaces.

---

## 5. Professor's requirements: where each one is met

| Requirement | Where | Evidence |
|---|---|---|
| Visual SLAM | M3v, RTAB-Map with RGB-D camera | M3v video, 3D map, rtabmap.db |
| Obstacle detection | Nav2 costmaps from LiDAR (static) plus dynamic_tracker (moving) | M2c final video, orange markers |
| Path planning with cost = distance + collision risk + battery + path complexity | M2c cost_planner, J = w_d·D + w_r·R + w_b(soc)·E + w_k·K | cost_core.py, unit tests, logged cost terms |
| Dynamic obstacles with real-time replanning | 2 Hz replanning via behaviour tree, walkers, tracker | `REPLAN #1-3` in the Nov 14 video and log |
| **Power saving** | see below | |
| **Cost-effectiveness** | see below | |

### Power saving: how the design saves energy
1. **Energy is in the planner's objective.** E (Wh) is estimated for every candidate path from a hover-power model: time in the air, slowing near walls, and each turn costing yaw time plus braking. Fewer turns and less time mean less energy.
2. **Battery-adaptive behaviour.** The energy weight rises as the battery drains (up to 3× at 0%), so a low drone automatically prefers the most energy-efficient route, even if it is riskier or longer in metres.
3. **Live battery feedback** from PX4 `battery_status` (not a guess).
4. **Smooth, slow flight.** Cruise 0.4 to 0.5 m/s and the complexity term avoids stop-start zig-zags. For a multirotor, hover time dominates energy, so a short, smooth mission is the efficient one.
5. **Sensor duty-cycling.** The camera runs at a low 320×240 at 5 Hz, only when needed, and camera_guard can switch it off. On real hardware this saves compute power on the companion computer.
6. **Mission ends itself.** It stops exploring when no frontiers are left (camera tour capped at 6 minutes), then returns home and lands. There is no wasted hover.
7. **Compute efficiency.** Planning on a down-sampled 0.1 m grid with weighted A\* is about 5× faster, which means a smaller companion computer is enough.

*Honest limit to state:* the energy model is a simple hover-power model (180 W for an x500-class drone), not measured on hardware. On a real drone you would calibrate it from flight logs.

### Cost-effectiveness: why this design is cheap
1. **One cheap 2D LiDAR does three jobs:** mapping (SLAM), localisation (odometry instead of GPS or motion capture) and obstacle detection. A 2D LiDAR such as RPLidar is far cheaper than a 3D LiDAR.
2. **A camera instead of a 3D LiDAR for the 3D map:** a small depth camera costs a fraction of a 3D LiDAR.
3. **No GPS module and no external positioning** (no motion-capture system or UWB beacons needed indoors).
4. **100% open-source software:** PX4, ROS 2, Nav2, slam_toolbox, RTAB-Map, Gazebo. There are no licence fees.
5. **Simulation-first development:** all tuning and every crash happened in Gazebo, so no propellers or frames were broken. Crashes we fixed in sim (doorways, takeoff jump, walker collisions) would each have cost parts on a real drone.
6. **Victim detection from the LiDAR map** needs no GPU on board (YOLO would need a Jetson-class computer).
7. **Standard x500 frame and PX4 flight controller:** common parts that are easy to replace.

(The detailed hardware model and parts cost are in the separate hardware thread.)

---

## 6. Likely professor questions, with answers

**Q1. Why not just use GPS?**
Indoors GPS signals are blocked or reflected by the walls and roof. Accuracy is many metres, which is useless in a 1.8 m doorway. Disaster sites (collapsed buildings, tunnels, basements) are GPS-denied by nature.

**Q2. How does the drone know where it is without GPS?**
rf2o matches consecutive LiDAR scans to measure motion. We send that to PX4's EKF2 as external vision. EKF2 fuses it with the IMU (fast), barometer (height) and magnetometer. slam_toolbox corrects long-term drift with loop closure.

**Q3. What is the difference between odometry and SLAM?**
Odometry is relative motion step by step, and it drifts. SLAM builds a map and recognises revisited places to correct the drift globally.

**Q4. What is a Kalman filter? Why "extended"?**
Predict with a motion model, then correct with measurements, weighting each by its uncertainty. "Extended" linearises non-linear models (rotation makes drone motion non-linear) around the current estimate.

**Q5. What was the hardest bug?**
The 1.5 m rf2o jump at takeoff. EKF2 believed the drone had teleported, so the controller over-corrected and the drone tipped. We proved rf2o's yaw was fine with a GPS-on comparison, then wrote a physics-based filter: any motion faster than 2.5 m/s cannot be real, so it is absorbed into an offset.

**Q6. Why Nav2, which is made for ground robots?**
At a fixed altitude, indoor flight is a 2D problem. Nav2 gives mature planning, control and recovery. Our cmd_vel_bridge converts its velocity commands to PX4 setpoints, which avoided writing a navigation stack from scratch.

**Q7. Explain your cost function. How did you choose the weights?**
(Write J on the board.) Distance is the baseline at weight 1. Risk is weighted 4 to 8, so one metre next to a wall "costs" like 4 to 8 extra metres. We raised it after the drone hugged door frames. Energy is scaled to "free-space metres" so the terms are comparable. Complexity at 0.6 per radian discourages zig-zags. The battery weight grows as charge falls. Weights can be changed live with `ros2 param set`.

**Q8. Is your planner optimal?**
With ε = 1, yes, on the grid: A\* with an admissible heuristic (octile distance × minimum cost per metre). We use ε = 1.2 for speed, which guarantees at most 20% above optimal.

**Q9. How does real-time replanning work?**
The behaviour tree asks our planner for a new path every 0.5 s using the latest costmap. When a walker blocks the path, its cells become costly and the new path goes around. We log each change as REPLAN.

**Q10. How do you tell a moving person from a wall?**
We freeze the static map once exploration is done. LiDAR points that land on cells known to be free (and more than 0.35 m from walls) must be new objects. We cluster them, match clusters frame to frame (nearest neighbour) to get velocity, and require several hits to avoid false alarms.

**Q11. Why did visual SLAM get 0 loop closures?**
Our simulated walls are plain grey with no features for the camera to match. RTAB-Map correctly rejected all 210 candidates rather than accept wrong ones. That is the safe behaviour. Real buildings or textured walls would give closures. The map stayed consistent because odometry came from the LiDAR.

**Q12. Why a memory guard?**
Gazebo's camera sensor leaks memory under WSL (683 to 1632 MB in 10 minutes). The guard turns the camera off before the system runs out of RAM, so a long mission degrades gracefully instead of crashing. It is the same principle as power or thermal management on a real drone.

**Q13. How do you detect victims? Why not deep learning?**
Geometry on the 3D LiDAR map: low clusters away from walls, classified by height, length and top shape (a person has a head, a crate is flat). It works without light, needs no GPU, and uses data we already have. YOLO with a camera would be the next upgrade on real hardware.

**Q14. How is this different from a real drone? What would change on hardware?**
Sensor noise, vibration, real battery curves and wind. You would tune PX4 (autotune, gyro and notch filters, hover thrust), calibrate the EKF2 noise parameters and the energy model from real logs, and run ROS 2 on a companion computer (Raspberry Pi 5 or Jetson). The software stack stays the same, which is the point of PX4 SITL.

**Q15. What does SITL mean?**
Software-In-The-Loop: the real PX4 flight code runs on the PC, and Gazebo simulates the physics and sensors. The same firmware flies real hardware.

**Q16. How do you know when exploration is finished?**
When explore_lite finds no reachable frontiers ("All frontiers traversed"). The drone then returns home and lands.

**Q17. What is a frontier, and how is the next one chosen?**
A frontier is the boundary between free and unknown space. explore_lite scores frontiers by size (more information) against distance (less travel) and picks the best.

**Q18. Why fly at 1.5 m?**
High enough to clear furniture and the walkers' heads, low enough that the 2D LiDAR plane hits walls and pillars, not the ceiling.

**Q19. What are NED and ENU?**
PX4 uses North-East-Down (z points down, so altitude is negative). ROS uses East-North-Up. Our nodes swap x and y and negate z (and convert quaternions) at the boundary.

**Q20. What are the limitations?**
A flat 2D-at-fixed-height assumption (no stairs or multiple floors), rf2o struggles in long featureless corridors, the energy model is not calibrated, it is simulation only, visual loop closure needs texture, and the victim classifier is rule-based.

**Q21. Who did what?**
Kishan: PX4 side (offboard control, the GPS-denied odometry into EKF2, the bridge, flight tuning). Yathivandith: perception (world, sensors, SLAM, 3D map, victims). Both: Nav2 and exploration.

---

## 7. Demo files to show

| Milestone | Video | One-click run |
|---|---|---|
| M1 | `media\videos_final\M1_demo_rviz_2026-11-04.mp4`, `M1_demo_gazebo_2026-11-04.mp4` | `code\m1_slam\demo\run_m1_demo.bat` |
| M2b | `media\videos_final\M2b_exploration_2026-11-14.mp4` | `code\m2b_exploration\demo\run_m2b_demo.bat` |
| M2c | `media\videos_final\M2c_costplanner_replanning_2026-11-14.mp4`, `M2c_final_dynamic_obstacles_2026-11-15.mp4` | `code\m2c_cost_planning\demo\run_m2c_demo.bat` |
| M3v | `media\videos_final\M3v_camera_vslam_2026-11-15.mp4` | `code\m3_visual_slam\demo\run_m3v_demo.bat` |
| M3 | pending (this week) | pending |

Repo: github.com/kishanballal/drone_slam (completed milestones only, with git tags per milestone).

## 8. 30-second numbers to quote
- Flight altitude 1.5 m, cruise 0.4 to 0.5 m/s, drone about 0.8 m wide, doors 1.8 m
- Replanning at 2 Hz. Weighted A\* is about 5× faster, at most 20% above optimal
- rf2o takeoff jump of about 1.5 m, rejected above 2.5 m/s. Yaw agreement with PX4 within 2 to 6°
- Camera 320×240 at 5 Hz. RTAB-Map 566 nodes, about 8 ms per update. Memory 683 to 1632 MB in 10.5 min, guard limit 1.5 GB growth
- Hover power model 180 W. Battery weight up to 3× at low charge
- 11 unit tests for the planner and tracker
