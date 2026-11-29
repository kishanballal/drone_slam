"""Offline tests for the per-floor helpers."""
import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))
from drone_floors.floors_core import floor_band, ground_connected  # noqa: E402
from drone_floors.two_floor_world import F2_Z, VICTIMS, boxes3d  # noqa: E402
from test_height import surface_voxels  # noqa: E402

PTS = surface_voxels(boxes3d())


def victim_box(x, y, z, h=0.35):
    xs = np.arange(x - 0.3, x + 0.31, 0.1)
    ys = np.arange(y - 0.2, y + 0.21, 0.1)
    zs = np.arange(z + 0.1, z + h + 1e-9, 0.1)
    return np.array([[a, b, c] for a in xs for b in ys for c in zs])


def test_victim_under_dropped_ceiling_keeps_its_shape():
    _n, _m, x, y, z, _yaw = VICTIMS[1]                     # under the 1.9 m dropped ceiling
    pts = np.vstack([PTS, victim_box(x, y, z)])
    rel = ground_connected(floor_band(pts, 0.0))
    near = rel[(abs(rel[:, 0] - x) < 0.25) & (abs(rel[:, 1] - y) < 0.15)]
    assert len(near) and near[:, 2].max() < 0.5             # ceiling at 1.9 m removed above it
    walls = rel[(abs(rel[:, 0] - (-6.0)) < 0.15) & (abs(rel[:, 1]) < 1.0)]
    assert walls[:, 2].max() > 2.5                          # walls (from the floor up) kept


def test_first_floor_band_is_relative_to_its_floor():
    _n, _m, x, y, z, _yaw = VICTIMS[3]
    pts = np.vstack([PTS, victim_box(x, y, z)])
    rel = ground_connected(floor_band(pts, F2_Z))
    near = rel[(abs(rel[:, 0] - x) < 0.25) & (abs(rel[:, 1] - y) < 0.15)]
    assert len(near) and 0.0 <= near[:, 2].min() and near[:, 2].max() < 0.5
    assert rel[:, 2].max() < 2.8                            # nothing of the ground floor or roof



def test_map_view_cuts_the_roof():
    try:
        from sensor_msgs.msg import PointCloud2
    except ImportError:
        import pytest
        pytest.skip('needs ROS (sensor_msgs)')
    from drone_floors.map_view import keep_below
    xyz = np.array([[0, 0, 0.5], [0, 0, 2.0], [0, 0, 3.0], [0, 0, 6.2]], np.float32)
    rec = np.zeros((4, 4), np.float32)
    rec[:, :3] = xyz
    c = PointCloud2()
    c.height, c.width, c.point_step, c.row_step = 1, 4, 16, 64
    c.data = rec.tobytes()
    out = keep_below(c, 2.6)
    z = np.frombuffer(bytes(out.data), np.float32).reshape(-1, 4)[:, 2]
    assert out.width == 2 and list(z) == [0.5, 2.0]


def test_scan_hits_on_the_low_ceiling_edge_are_dropped_but_walls_kept():
    """Run 3 in Gazebo: the 2D scan hit the dropped ceiling's edge and made a wall in the 2D map."""
    from drone_floors.floors_core import OverhangGrid
    pts = surface_voxels(boxes3d())
    g = OverhangGrid(pts[pts[:, 2] >= 0.1], 0.0)
    ends = np.array([[4.15, -1.0],     # dropped ceiling's west edge (x 4.1, bottom 1.9 m)
                     [4.15, 0.5],
                     [2.0, -3.5],      # f1 divider wall (x 2.0)
                     [-6.0, 0.0],      # outer west wall
                     [-3.8, 5.2]])     # side of the rubble pile: stands on the floor
    assert list(g.drop_mask(ends)) == [True, True, False, False, False]
