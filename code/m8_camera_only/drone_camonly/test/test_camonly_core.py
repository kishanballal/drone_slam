import math

import numpy as np

from drone_camonly.camonly_core import FlowOdometry, band_scan, optical_to_base


def test_camera_centre_ray_points_forward_and_down():
    p = optical_to_base(np.array([[0.0, 0.0, 1.0]]))[0] - np.array([0.15, 0.0, 0.05])
    assert abs(math.atan2(-p[2], p[0]) - 0.35) < 1e-6 and abs(p[1]) < 1e-9


def test_wall_ahead_gives_scan_and_floor_is_ignored():
    # wall 3 m ahead (x = 3.12 from the scan origin at 0.12), floor 1.5 m below
    ys = np.linspace(-1.5, 1.5, 61)
    zs = np.linspace(-1.0, 1.0, 21)
    wall = np.array([[3.12, y, z] for y in ys for z in zs])
    floor = np.array([[x, y, -1.5] for x in np.linspace(1, 3, 20) for y in ys])
    ranges, inc = band_scan(np.vstack([wall, floor]), alt=1.5)
    mid = len(ranges) // 2
    assert abs(ranges[mid] - 3.0) < 0.02
    assert np.isinf(ranges[0]) and np.isinf(ranges[-1])   # 1.5 m wide wall at 3 m: +-27 deg only
    assert np.all(ranges[np.isfinite(ranges)] >= 2.99)    # no floor hits


def test_on_the_ground_floor_never_becomes_an_obstacle():
    floor = np.array([[x, y, -0.2] for x in np.linspace(0.5, 4, 30) for y in np.linspace(-2, 2, 30)])
    ranges, _ = band_scan(floor, alt=0.2)
    assert np.all(np.isinf(ranges))


def test_flow_odometry_drifts_slowly():
    f = FlowOdometry()
    t, x, y, yaw = 0.0, 0.0, 0.0, 0.0
    f.update(t, x, y, yaw)
    # fly a 10 x 6 m rectangle twice at 0.5 m/s, 50 Hz (64 m)
    for _ in range(2):
        for heading, length in ((0, 10), (math.pi / 2, 6), (math.pi, 10), (-math.pi / 2, 6)):
            yaw = heading
            for _ in range(int(length / 0.5 * 50)):
                t += 0.02
                x += 0.5 * math.cos(heading) * 0.02
                y += 0.5 * math.sin(heading) * 0.02
                f.update(t, x, y, yaw)
    err, yaw_deg = f.error()
    assert 0.02 < err < 1.5          # drifts, but well under 2% of 64 m + noise
    assert abs(yaw_deg) < 2.0


def test_scan_grid_wall_and_free_space():
    from drone_camonly.camonly_core import ScanGrid
    g = ScanGrid(size_m=20.0, res=0.05)
    ranges = np.full(139, np.inf)
    ranges[60:80] = 3.0                      # wall 3 m ahead, the rest sees nothing within 5 m
    for _ in range(3):
        g.add_scan((0.0, 0.0, 0.0), ranges, -0.6, 1.2 / 138, free_range=5.0)
    occ = g.occupancy()
    r, c = g.cells(3.0, 0.0)
    assert occ[r, c] == 100
    r, c = g.cells(1.5, 0.0)
    assert occ[r, c] == 0
    r, c = g.cells(4.0, -1.5)                # inside the camera view, no wall: free
    assert occ[r, c] == 0
    r, c = g.cells(-2.0, 0.0)                # behind the drone: never seen
    assert occ[r, c] == -1
    r, c = g.cells(0.0, 0.0)
    assert occ[r, c] == 0                    # drone's own cell is inside the known map


def test_scan_grid_turned_pose():
    from drone_camonly.camonly_core import ScanGrid
    g = ScanGrid(size_m=20.0, res=0.05)
    ranges = np.full(139, 2.0)
    for _ in range(3):
        g.add_scan((1.0, 1.0, math.pi / 2), ranges, -0.6, 1.2 / 138)
    r, c = g.cells(1.0, 3.0)
    assert g.occupancy()[r, c] == 100
