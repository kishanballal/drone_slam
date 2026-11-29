"""Depth image -> 3D points, with the noise of a small stereo camera (no ROS, unit-tested)."""
import numpy as np


def pixel_rays(fx, fy, cx, cy, width, height, stride):
    """Unit-depth rays (x/z, y/z) for every `stride`-th pixel, optical frame (x right, y down, z ahead).
    Returns (rows, cols, rx, ry): pixel indices and ray slopes, all 2D arrays."""
    us = np.arange(stride // 2, width, stride)
    vs = np.arange(stride // 2, height, stride)
    cols, rows = np.meshgrid(us, vs)
    return rows, cols, (cols - cx) / fx, (rows - cy) / fy


def depth_array(data, encoding, width, height):
    """ROS Image bytes -> float32 metres (32FC1 metres or 16UC1 millimetres)."""
    if encoding == '16UC1':
        return np.frombuffer(data, np.uint16).reshape(height, width).astype(np.float32) / 1000.0
    return np.frombuffer(data, np.float32).reshape(height, width)


def stereo_sigma(z, a=0.003, b=0.005):
    """1-sigma depth error of a short-baseline stereo camera: grows with distance squared.
    a = 0.003 -> about 5 cm at 4 m, 11 cm at 6 m (OAK-D Lite class, 7.5 cm baseline)."""
    return b + a * z * z


def depth_to_points(depth, rays, min_depth=0.35, max_depth=6.0, noise_a=0.003, noise_b=0.005,
                    rng=None):
    """Sampled depth pixels -> Nx3 float32 points in the optical frame.
    Drops no-return pixels (inf/nan/0) and pixels outside [min_depth, max_depth]."""
    rows, cols, rx, ry = rays
    z = depth[rows, cols].astype(np.float64)
    ok = np.isfinite(z) & (z >= min_depth) & (z <= max_depth)
    z, rx, ry = z[ok], rx[ok], ry[ok]
    if rng is not None and len(z) and (noise_a > 0 or noise_b > 0):
        z = z + rng.normal(0.0, 1.0, len(z)) * stereo_sigma(z, noise_a, noise_b)
    return np.stack([rx * z, ry * z, z], axis=1).astype(np.float32)
