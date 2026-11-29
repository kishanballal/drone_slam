"""M6 helpers shared by the per-floor nodes (no ROS: unit-tested offline)."""
import numpy as np


def floor_band(pts, floor_z, height=2.8):
    """Voxels of one storey, with z made relative to its floor."""
    keep = (pts[:, 2] > floor_z - 0.1) & (pts[:, 2] < floor_z + height)
    out = pts[keep].copy()
    out[:, 2] -= floor_z
    return out


def ground_connected(rel, cell=0.1, gap=0.35):
    """Keep only voxels that stack up from the floor without a gap (walls, furniture, victims);
    drop things hanging from above (dropped ceilings, beams, the slab), which otherwise make a
    victim under them look like a tall column. rel: (N, 3) with z relative to the floor."""
    if len(rel) == 0:
        return rel
    keys = np.floor(rel[:, :2] / cell).astype(np.int64)
    order = np.lexsort((rel[:, 2], keys[:, 1], keys[:, 0]))
    k, z = keys[order], rel[order, 2]
    new_col = np.r_[True, np.any(np.diff(k, axis=0) != 0, axis=1)]
    keep = np.zeros(len(z), bool)
    top = 0.0
    for idx in range(len(z)):
        if new_col[idx]:
            top = 0.0
            broken = False
        if not broken and z[idx] - top <= gap:
            keep[idx] = True
            top = max(top, z[idx])
        else:
            broken = True
    out = np.empty_like(keep)
    out[order] = keep
    return rel[out]


def floor_number(levels, z):
    """Storey number (1 = lowest) of floor level z among the levels flown so far (any storey
    height). levels: list kept by the caller; z is added if it is new."""
    if all(abs(z - v) > 0.5 for v in levels):
        levels.append(z)
    ordered = sorted(levels)
    return 1 + min(range(len(ordered)), key=lambda i: abs(ordered[i] - z))


class OverhangGrid:
    """Top view of the 3D map for the 2D-scan filter.

    grounded: a column with something standing on the floor (floor + 0.15 .. floor + low; low is
              kept well under a ceiling, which the map smears ~0.7 m downwards), i.e. a
              real wall, door frame, furniture or person: the 2D LiDAR may hit it.
    overhang: a column with structure only higher up (a dropped ceiling, beam, slab edge).
    Run 3 in Gazebo: the 2D LiDAR (tilting as the drone pitched) hit the edge of the low ceiling,
    slam_toolbox drew a wall there, and the room behind it was never explored."""

    def __init__(self, pts, floor_z, cell=0.1, low=0.7, high=3.0, flat_win=0.5, flat_range=0.5):
        self.cell = cell
        rel = pts[:, 2] - floor_z
        g = pts[(rel > 0.15) & (rel < low)]
        o = pts[(rel >= low) & (rel < high)]
        allp = np.vstack([g[:, :2], o[:, :2]]) if len(g) + len(o) else np.zeros((0, 2))
        if len(allp) == 0:
            self.origin, self.grounded, self.overhang = np.zeros(2), np.zeros((0, 0), bool), \
                np.zeros((0, 0), bool)
            return
        self.origin = allp.min(axis=0) - 2 * cell
        shape = tuple((np.ceil((allp.max(axis=0) - self.origin) / cell) + 3).astype(int))
        gr = np.zeros(shape, bool)
        bottom = np.full(shape, np.inf)
        if len(g):
            k = ((g[:, :2] - self.origin) / cell).astype(int)
            gr[k[:, 0], k[:, 1]] = True
        if len(o):
            k = ((o[:, :2] - self.origin) / cell).astype(int)
            np.minimum.at(bottom, (k[:, 0], k[:, 1]), o[:, 2] - floor_z)
        ov = np.isfinite(bottom)
        # 2 cells of slack each way: a wall seen a little off by the 3D LiDAR still counts
        d = gr.copy()
        for di in (-2, -1, 1, 2):
            d |= np.roll(gr, di, axis=0)
        e = d.copy()
        for dj in (-2, -1, 1, 2):
            e |= np.roll(d, dj, axis=1)
        self.grounded = e
        ov &= ~e
        # only FLAT overhangs (a ceiling, a beam): within flat_win the undersides are level.
        # Steps seen only from the top rise along the stairs and stay in the scan (run 4 in
        # Gazebo: removing them left slam_toolbox with too little to match and the map jumped).
        w = int(round(flat_win / cell))
        # vectorised (run 5: a per-cell Python loop here took seconds on a busy laptop, the scan
        # filter fell behind and Nav2 / slam_toolbox got their scans late: the drone never moved)
        hi = np.where(ov, bottom, -np.inf)
        lo = np.where(ov, bottom, np.inf)
        cnt = ov.astype(np.int32)
        mx, mn, n = hi.copy(), lo.copy(), cnt.copy()
        H, W = ov.shape
        for di in range(-w, w + 1):
            for dj in range(-w, w + 1):
                if di == 0 and dj == 0:
                    continue
                a0, a1 = max(0, di), H + min(0, di)
                b0, b1 = max(0, dj), W + min(0, dj)
                sl = (slice(a0, a1), slice(b0, b1))
                src = (slice(a0 - di, a1 - di), slice(b0 - dj, b1 - dj))
                np.maximum(mx[sl], hi[src], out=mx[sl])
                np.minimum(mn[sl], lo[src], out=mn[sl])
                n[sl] += cnt[src]
        flat = ov & (n >= 8) & (mx - mn <= flat_range)
        self.overhang = flat

    def drop_mask(self, xy):
        """True for scan end points (N, 2) that hit only an overhang (unknown space: kept)."""
        if self.grounded.size == 0 or len(xy) == 0:
            return np.zeros(len(xy), bool)
        k = np.floor((xy - self.origin) / self.cell).astype(int)
        ok = (k[:, 0] >= 0) & (k[:, 1] >= 0) & (k[:, 0] < self.grounded.shape[0]) & \
            (k[:, 1] < self.grounded.shape[1])
        out = np.zeros(len(xy), bool)
        kk = k[ok]
        hit = np.zeros(len(kk), bool)
        for di in (-1, 0, 1):          # look one cell around the end point for the overhang
            for dj in (-1, 0, 1):
                a = (kk[:, 0] + di).clip(0, self.grounded.shape[0] - 1)
                b = (kk[:, 1] + dj).clip(0, self.grounded.shape[1] - 1)
                hit |= self.overhang[a, b]
        g = self.grounded[kk[:, 0], kk[:, 1]]
        out[np.nonzero(ok)[0]] = hit & ~g
        return out
