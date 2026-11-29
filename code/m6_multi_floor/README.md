# M6: two floors, stairs, and a flight height that adapts

The drone explores a 2-storey building with GPS off. It changes its flight height by itself when
the 3D map shows a low ceiling or rubble, finds the staircase, flies up along it, makes a new map of
floor 2, and pins victims on both floors.

```
code\m6_multi_floor\demo\run_m6_demo.bat        (Gazebo headless, RViz only: much lighter)
code\m6_multi_floor\demo\run_m6_demo.bat gui    (also opens the Gazebo window)
```

![two-floor building](two_floor_preview.png)

## The building (`two_floor_site`, 16 x 12 m)
- Ground floor (0-3 m) and first floor (3.2-6.2 m), concrete slab between them, roof on top.
- Straight stairs: 16 steps, 0.2 m high and 0.25 m deep, 2 m wide, under a 5 x 3.5 m opening in the slab.
- Two height tests on the ground floor: a dropped ceiling at 1.9 m (the drone must fly lower)
  and a 1.1 m rubble pile (it must fly higher). 6 victims, 3 on each floor. All doors 1.8 m.

## How it works (package `drone_floors`)
| Part | What it does |
|---|---|
| `height_core.py` + `height_node.py` | Looks at the 3D-map voxels in a tube around and ahead of the drone. Things standing on the floor set a lower limit (+0.6 m clearance), things hanging from above set an upper limit (-0.6 m); walls are ignored (Nav2 handles them). Flies at 1.5 m unless a limit says otherwise, changes height at 0.4 m/s. |
| `height_bridge.py` | The M2b cmd_vel bridge, but it follows `/drone/altitude_target` in the air. |
| `stairs_core.py` + `floor_manager.py` | Finds stairs in the 3D map: columns whose height rises 0.35-1.4 m per metre in one direction, by at least 1.5 m, with **no ceiling above** (the stairwell opening). Plans a climb 1.2 m above the steps that stays under the slab until the whole drone is inside the opening, slid sideways to where the opening is widest. Flies to the foot with Nav2, then climbs smoothly (a target point slides along the path, so it moves forward and up together). At the top it moves off the stairwell to solid floor it has seen (the floor-2 landing spot), publishes the new floor level and restarts the 2D map. |
| fixed `world` frame | A new 2D map starts from the drone's odometry, which drifts. Before each reset the floor manager stores the old map -> odom correction as a static `world` -> `map` transform, so the 3D map, victims and RViz stay in one frame across floors. |
| `floor_nodes.py` | M3 3D map, M3 victim detector and M4 search route, made floor-aware: the detector only looks at the current storey (and drops things hanging from above, so a victim under the low ceiling is still found); the search route restarts on each floor. |
| `map_view.py` | See-through 3D view: everything above the current floor's ceiling is cut away (roof off), and after exploration the building is shown at 35% opacity so pins and paths show through. The saved .ply keeps everything. |

## Mission (tab 4)
1. Explore floor 1 (up to 5 min), with height changes. 2. Own search route on floor 1.
3. Find the stairs, climb to floor 2. 4. New 2D map, explore floor 2, own search route.
5. See-through view, save maps and victims, land on floor 2. Results: `media\m6\`.

Small additions to older code, all with defaults that keep M1-M5 unchanged: M2b launch `bridge_pkg` / `bridge_exe`,
M4 search route `see_min` (floor closer than this to the path counts as not seen: the 3D LiDAR is blind right under the drone),
M1 launch `scan_out` and M2a launch `rf2o_scan` (only used by the optional overhang scan filter, `M6_SCAN_FILTER=1`, off by default).

## Result (Nov 29, 2026, run 9, GPS off)
| | M6 |
|---|---|
| Victims | all 6 found (3 per floor), 0.08-0.39 m error, no false pins |
| Flight height | flew lower under the 1.9 m ceiling (1.25 m) and higher over the rubble, by itself |
| Stairs | found (3.2 m rise), climbed in 68 s, floor 2 measured at 3.0 m |
| Search routes | floor 1: 2/2 stops (29 m), floor 2: 4/4 stops (24 m), both back home |
| Mission time | 480 s (explore F1 108 s, route F1 108 s, climb 68 s, F2 explore + route 196 s) |

Files: `media/m6/` (victims.csv, both floors' 2D maps and search routes, 3D map .ply, run log, times).
The road there (9 Gazebo runs) is in the git history: ceiling-aware climb, smooth climb, landing spot, sideways
climb line, fixed world frame.

Offline checks: `cd drone_floors && python3 -m pytest -q test` (world, height planner, stairs, per-floor helpers).
