"""Math for the camera-only drone (no ROS, unit-tested).

* depth camera points -> 2D laser scan at flight height (replaces the LiDAR)
* simulated MTF-01 optical flow sensor -> 2D odometry (replaces rf2o)
"""
import math

import numpy as np


# ---------------------------------------------------------------- depth -> scan
def optical_to_base(pts, cam_xyz=(0.15, 0.0, 0.05), pitch=0.35):
    """Optical frame (x right, y down, z ahead) -> base_link FLU, camera pitched `pitch` rad down."""
    p_cl = np.stack([pts[:, 2], -pts[:, 0], -pts[:, 1]], axis=1)       # -> camera_link (FLU)
    c, s = math.cos(pitch), math.sin(pitch)
    ry = np.array([[c, 0.0, s], [0.0, 1.0, 0.0], [-s, 0.0, c]])        # +pitch = nose down
    return p_cl @ ry.T + np.asarray(cam_xyz)


def band_scan(pts_level, alt, origin_xy=(0.12, 0.0), below=0.4, above=0.5, floor_min=0.3,
              angle_min=-0.70, angle_max=0.70, n_beams=161, range_min=0.35, range_max=5.0):
    """Points in the level body frame (x ahead, z up from base_link) -> scan ranges.

    Keeps points whose height above the floor (alt + z) is within [alt - below, alt + above]
    and above `floor_min` (never the floor itself, also on the ground before take-off).
    Each beam gets the nearest point in its angle bin; beams with no point are inf (no return).
    Returns (ranges float32[n_beams], angle_increment)."""
    inc = (angle_max - angle_min) / (n_beams - 1)
    ranges = np.full(n_beams, np.inf, np.float32)
    if len(pts_level) == 0:
        return ranges, inc
    h = alt + pts_level[:, 2]
    keep = (h >= max(alt - below, floor_min)) & (h <= alt + above)
    p = pts_level[keep]
    dx, dy = p[:, 0] - origin_xy[0], p[:, 1] - origin_xy[1]
    r = np.hypot(dx, dy)
    a = np.arctan2(dy, dx)
    ok = (r >= range_min) & (r <= range_max) & (a >= angle_min - inc / 2) & (a <= angle_max + inc / 2)
    if not np.any(ok):
        return ranges, inc
    idx = np.clip(np.round((a[ok] - angle_min) / inc).astype(int), 0, n_beams - 1)
    np.minimum.at(ranges, idx, r[ok].astype(np.float32))
    return ranges, inc


# ---------------------------------------------------------------- flow sensor model
class FlowOdometry:
    """Simulated MTF-01 flow + ToF sensor and dead reckoning.

    A real flow sensor measures the body-frame ground speed (forward, left). Its errors:
      * scale error (lens / height error), fixed per flight: `scale_err`
      * white noise on each speed sample: `vel_noise` m/s
      * heading comes from the gyro + compass: the gyro drifts (`yaw_walk` rad/sqrt(s)) and the
        compass pulls it back over `yaw_tau` s, so the error wanders around +-0.5 deg
    Position = integral of the measured speed rotated by the drifting heading, so it drifts
    like the real thing; slam_toolbox (camera scan) corrects map -> odom on top of it.
    """

    def __init__(self, scale_err=0.015, vel_noise=0.05, yaw_walk=math.radians(0.1), yaw_tau=60.0,
                 seed=3):
        self.rng = np.random.default_rng(seed)
        self.scale = 1.0 + scale_err
        self.vel_noise = vel_noise
        self.yaw_walk = yaw_walk
        self.yaw_tau = yaw_tau
        self.prev = None          # (t, x, y, yaw) true
        self.x = self.y = 0.0     # estimate (odom frame = start pose)
        self.yaw_err = 0.0
        self.origin = None        # true (x, y, yaw) at start
        self.v_body = (0.0, 0.0)

    def yaw(self, yaw_true):
        return wrap(yaw_true - self.origin[2] + self.yaw_err)

    def update(self, t, x, y, yaw):
        """Feed one true pose (world). Returns the estimate (x, y, yaw) in the odom frame."""
        if self.origin is None:
            self.origin = (x, y, yaw)
            self.prev = (t, x, y, yaw)
            return 0.0, 0.0, 0.0
        dt = t - self.prev[0]
        if dt <= 1e-4:
            return self.x, self.y, self.yaw(yaw)
        dt = min(dt, 0.2)                     # data gap: do not integrate a huge step
        vx, vy = (x - self.prev[1]) / dt, (y - self.prev[2]) / dt
        c, s = math.cos(yaw), math.sin(yaw)
        fwd, left = c * vx + s * vy, -s * vx + c * vy                  # what the sensor sees
        fwd = self.scale * fwd + self.vel_noise * self.rng.standard_normal()
        left = self.scale * left + self.vel_noise * self.rng.standard_normal()
        self.v_body = (fwd, left)
        self.yaw_err += (-self.yaw_err * dt / self.yaw_tau
                         + self.yaw_walk * math.sqrt(dt) * self.rng.standard_normal())
        ye = self.yaw(yaw)
        ce, se = math.cos(ye), math.sin(ye)
        self.x += (ce * fwd - se * left) * dt
        self.y += (se * fwd + ce * left) * dt
        self.prev = (t, x, y, yaw)
        return self.x, self.y, ye

    def error(self):
        """Drift so far: distance between estimate and truth (m), heading error (deg)."""
        if self.prev is None:
            return 0.0, 0.0
        ox, oy, oyaw = self.origin
        c, s = math.cos(-oyaw), math.sin(-oyaw)
        tx, ty = self.prev[1] - ox, self.prev[2] - oy
        tx, ty = c * tx - s * ty, s * tx + c * ty
        return math.hypot(self.x - tx, self.y - ty), math.degrees(self.yaw_err)


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


# ---------------------------------------------------------------- 2D occupancy map from scans
class ScanGrid:
    """Log-odds occupancy grid filled from camera scans at known poses (odometry mapping).

    Replaces slam_toolbox for the camera-only drone: no scan matching, so no TF time matching
    either. Beams with a hit: free along the ray, occupied at the end. Beams without a hit:
    free out to `free_range` (the camera saw no wall at flight height there)."""

    def __init__(self, size_m=40.0, res=0.05, hit=0.85, miss=-0.4, lo=-2.0, hi=3.5):
        self.res = res
        self.n = int(round(size_m / res))
        self.origin = -size_m / 2.0                      # map centred on the take-off point
        self.L = np.zeros((self.n, self.n), np.float32)  # [row = y, col = x]
        self.hit, self.miss, self.lo, self.hi = hit, miss, lo, hi

    def cells(self, x, y):
        c = np.floor((np.asarray(x) - self.origin) / self.res).astype(int)
        r = np.floor((np.asarray(y) - self.origin) / self.res).astype(int)
        return r, c

    def add_scan(self, pose, ranges, angle_min, angle_inc, free_range=5.0, origin_xy=(0.0, 0.0)):
        """pose = (x, y, yaw) of base_link in the map; origin_xy = scan frame offset in base_link."""
        x, y, yaw = pose
        c, s = math.cos(yaw), math.sin(yaw)
        sx = x + c * origin_xy[0] - s * origin_xy[1]
        sy = y + s * origin_xy[0] + c * origin_xy[1]
        r = np.asarray(ranges, np.float64)
        a = yaw + angle_min + angle_inc * np.arange(len(r))
        hit = np.isfinite(r)
        length = np.where(hit, r, free_range)
        free = np.zeros((self.n, self.n), bool)
        step = self.res / 2.0
        for k in range(len(r)):                          # <= 139 beams, vectorised along each ray
            t = np.arange(0.0, max(length[k] - self.res, 0.0), step)
            rr, cc = self.cells(sx + t * math.cos(a[k]), sy + t * math.sin(a[k]))
            ok = (rr >= 0) & (rr < self.n) & (cc >= 0) & (cc < self.n)
            free[rr[ok], cc[ok]] = True
        hr, hc = self.cells(sx + r[hit] * np.cos(a[hit]), sy + r[hit] * np.sin(a[hit]))
        ok = (hr >= 0) & (hr < self.n) & (hc >= 0) & (hc < self.n)
        occ = np.zeros((self.n, self.n), bool)
        occ[hr[ok], hc[ok]] = True
        free &= ~occ
        self.L[free] += self.miss
        self.L[occ] += self.hit
        np.clip(self.L, self.lo, self.hi, out=self.L)

    def occupancy(self):
        """int8 grid for nav_msgs/OccupancyGrid: -1 unknown, 0 free, 100 occupied."""
        g = np.full(self.L.shape, -1, np.int8)
        g[self.L < -0.3] = 0
        g[self.L > 0.6] = 100
        return g
