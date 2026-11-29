import numpy as np

from drone_budget.depth_core import depth_array, depth_to_points, pixel_rays, stereo_sigma


def rays320():
    # 320x240, 73 deg wide (hfov 1.27 rad) like the model
    fx = 160 / np.tan(1.27 / 2)
    return pixel_rays(fx, fx, 159.5, 119.5, 320, 240, 4)


def test_flat_wall_at_3m_without_noise():
    d = np.full((240, 320), 3.0, np.float32)
    pts = depth_to_points(d, rays320(), noise_a=0, noise_b=0)
    assert pts.shape == (80 * 60, 3)
    assert np.allclose(pts[:, 2], 3.0)
    half_w = 3.0 * np.tan(1.27 / 2)
    assert abs(pts[:, 0].max() - half_w) < 0.1 and abs(pts[:, 0].min() + half_w) < 0.1


def test_drops_no_return_and_out_of_range():
    d = np.full((240, 320), 3.0, np.float32)
    d[:120] = np.inf          # sky / beyond far clip
    d[120:, :160] = 0.1       # too close
    pts = depth_to_points(d, rays320(), noise_a=0, noise_b=0)
    assert len(pts) == 30 * 40
    assert np.all(pts[:, 1] > 0)       # only lower half (y down) and right half
    assert np.all(pts[:, 0] > 0)
    d[:] = 7.0
    assert len(depth_to_points(d, rays320(), max_depth=6.0)) == 0


def test_noise_grows_with_distance():
    assert stereo_sigma(4.0) > 3 * stereo_sigma(1.5)
    rng = np.random.default_rng(1)
    for z, tol in ((1.0, 0.015), (4.0, 0.08)):
        d = np.full((240, 320), z, np.float32)
        pts = depth_to_points(d, rays320(), rng=rng)
        assert abs(np.std(pts[:, 2]) - stereo_sigma(z)) < tol * 0.5
        assert abs(np.mean(pts[:, 2]) - z) < 0.01


def test_16bit_millimetres():
    raw = np.full((2, 3), 1500, np.uint16).tobytes()
    assert np.allclose(depth_array(raw, '16UC1', 3, 2), 1.5)
    raw = np.full((2, 3), 2.25, np.float32).tobytes()
    assert np.allclose(depth_array(raw, '32FC1', 3, 2), 2.25)
