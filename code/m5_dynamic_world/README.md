# M5: new rescue site with walking people (dynamic mapping)

A **new building** (not the M0-M4 one), with **3 people walking around** while the drone maps it and
**5 still victims** to find. Everything from M2-M4 is reused unchanged: GPS-off SLAM, Nav2 +
explore_lite, the M2c people tracker, the M3 3D map + victim detector and the M4 self-planned search route.

**World `rescue_site`** (24 x 18 m, made by `drone_dynamic/tools/make_rescue_world.py` from building.sdf's
physics/plugins; building.sdf itself is not changed): one corridor (the drone starts in it), 3 rooms
to the north (2 of them joined by an inner door), 2 big rooms to the south, 1.8 m doors, beds, tables,
crates, pillars, a cabinet and a shelf. Preview: `rescue_site_preview.png`.

| | where | moves |
|---|---|---|
| person 1 | corridor, west half | 8 m along x, 0.4 m/s |
| person 2 | SE ward | 5 m along x, 0.3 m/s |
| person 3 | NE store | 3.4 m along y, 0.3 m/s |
| victims 1-5 | NW ward (sitting), N office (lying), NE store (sitting), SW hall (lying), SE ward (lying) | still |

**What makes it dynamic mapping**
1. *2D:* people are seen in the 2D scan. The M2c tracker separates them from the map (anything on free
   floor away from walls) and shows each one live in RViz with an id and its speed. The map copy is refreshed
   every 2 s because here the map is still being built while people walk (M2c froze it once).
   Nav2's costmaps avoid them, and a person waits when the drone is close ahead.
2. *3D:* new node `cloud_people_filter` removes every 3D LiDAR point within 0.7 m of a tracked person before
   it reaches the M3 height map. Without it each walker leaves a 2 m tall "ghost wall" trail in the 3D map.
3. *Victims vs people:* the still victims are pinned; the walking people are not (they are tracked
   as moving, kept out of the 3D map, and are too tall for the victim classes anyway).
4. The M4 route planner works out the search stops for this new building by itself: no hand-written stops.

Run: `code\m5_dynamic_world\demo\run_m5_demo.bat` (add `gui` for recordings). Results go to `media\m5`:
`m5_run.log`, `m5_times.txt`, `victims.csv`, `search_route.txt/.png`, 2D map, 3D map `.ply`.
Offline tests: `python3 -m pytest -q drone_dynamic/test` (world checks: victims and walking paths clear of
furniture, every victim reachable through the doors with drone clearance; people-filter geometry).

**Gazebo run (Nov 29, 2026):** all 5 victims found (0.07-0.45 m), 3 walking people tracked live and kept out of the 3D map (1.8 M people points removed), the drone planned 7 search stops for this new building by itself and reached all of them (72 m), 2D map clean. Mission 554 s.
