"""Synthetic checks of the core functions of scripts/analyze_plane_lag.py."""
from __future__ import annotations

import importlib.util
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

_PATH = Path(__file__).resolve().parents[1] / "scripts" / "analyze_plane_lag.py"
_spec = importlib.util.spec_from_file_location("analyze_plane_lag", _PATH)
apl = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(apl)

K = np.array([[1400.0, 0, 960], [0, 1400.0, 720], [0, 0, 1]])


def _plane_scene(rng, n_plane=400, n_off=150):
    """Camera looking down at a table 0.25 m away, tilted; plus points of an object above it."""
    n = Rotation.from_rotvec([0.35, -0.2, 0.0]).apply([0, 0, 1.0])
    d = 0.25
    uv = rng.uniform([100, 100], [1820, 1340], (n_plane, 2))
    Xp = apl.lift_on_plane(uv, K, n, d)
    Xo = apl.lift_on_plane(rng.uniform([700, 500], [1200, 900], (n_off, 2)), K, n, d) - n * rng.uniform(0.02, 0.1, (n_off, 1))
    return Xp, Xo, n, d


def _motion(rng):
    T = np.eye(4)
    T[:3, :3] = Rotation.from_rotvec(np.deg2rad([1.5, -2.0, 4.0])).as_matrix()
    T[:3, 3] = [0.012, -0.006, 0.003]
    return T


def test_fit_plane_recovers_plane_with_outliers():
    rng = np.random.default_rng(0)
    Xp, Xo, n, d = _plane_scene(rng)
    X = np.vstack([Xp + rng.normal(0, 0.001, Xp.shape), Xo])
    n_hat, d_hat, inl = apl.fit_plane(X, np.random.default_rng(1))
    assert abs(abs(n_hat @ n) - 1) < 1e-3
    assert abs(d_hat - d) < 2e-3
    assert inl[: len(Xp)].mean() > 0.99 and inl[len(Xp):].mean() < 0.05


def test_homography_matches_projection_of_moved_plane_points():
    rng = np.random.default_rng(2)
    Xp, _, n, d = _plane_scene(rng)
    T = _motion(rng)
    uv_a = Xp[:, :2] / Xp[:, 2:3] * 1400 + [960, 720]
    Xb = Xp @ T[:3, :3].T + T[:3, 3]
    uv_b = Xb[:, :2] / Xb[:, 2:3] * 1400 + [960, 720]
    H = apl.plane_homography(K, K, T, n, d)
    assert np.abs(apl.apply_h(H, uv_a) - uv_b).max() < 1e-6
    f_pred, f_rot = apl.predicted_flows(uv_a, K, K, T, n, d)
    assert np.allclose(f_pred, uv_b - uv_a, atol=1e-6)
    # rotation-only part equals the flow of points at infinity
    R_only = T.copy(); R_only[:3, 3] = 0
    assert np.allclose(f_rot, apl.predicted_flows(uv_a, K, K, R_only, n, d)[0], atol=1e-6)


def test_lag_estimates_recover_injected_factor():
    rng = np.random.default_rng(3)
    Xp, _, n, d = _plane_scene(rng)
    T = _motion(rng)
    uv_a = Xp[:, :2] / Xp[:, 2:3] * 1400 + [960, 720]
    f_pred, f_rot = apl.predicted_flows(uv_a, K, K, T, n, d)
    s = 0.72
    f_obs = s * f_pred + rng.normal(0, 0.05, f_pred.shape)
    along, across = apl.lag_components(f_obs, f_pred)
    assert abs(np.median(along) - s) < 0.01
    assert abs(np.median(across)) < 0.01
    assert abs(apl.pooled_ratio(f_obs, f_pred) - s) < 0.005
    a, b = apl.two_factor_fit(f_obs, f_rot, f_pred - f_rot)
    assert abs(a - s) < 0.02 and abs(b - s) < 0.02
    # only the translational part scaled: alpha stays 1
    a, b = apl.two_factor_fit(f_rot + 0.3 * (f_pred - f_rot), f_rot, f_pred - f_rot)
    assert abs(a - 1) < 1e-6 and abs(b - 0.3) < 1e-6


def test_synthetic_points_keep_plane_and_scale_image_motion():
    rng = np.random.default_rng(4)
    Xp, Xo, n, d = _plane_scene(rng)
    X = np.vstack([Xp, Xo]); on = np.r_[np.ones(len(Xp), bool), np.zeros(len(Xo), bool)]
    T = _motion(rng)
    Xb = apl.synthetic_points(X, on, K, K, T, n, d, s=0.5)
    exact = X @ T[:3, :3].T + T[:3, 3]
    assert np.allclose(Xb[~on], exact[~on])
    n_b = T[:3, :3] @ n
    assert np.abs(Xb[on] @ n_b - (d + n_b @ T[:3, 3])).max() < 1e-9   # lifted on the true plane in frame b
    pa = X[on, :2] / X[on, 2:3] * 1400 + [960, 720]
    pb = exact[on, :2] / exact[on, 2:3] * 1400 + [960, 720]
    pl = Xb[on, :2] / Xb[on, 2:3] * 1400 + [960, 720]
    assert np.allclose(pl, pa + 0.5 * (pb - pa), atol=1e-6)
    assert np.allclose(apl.synthetic_points(X, on, K, K, T, n, d, s=1.0), exact, atol=1e-9)


def test_linearised_prediction_identity_and_plane_only_scaling():
    rng = np.random.default_rng(5)
    Xp, Xo, n, d = _plane_scene(rng)
    X = np.vstack([Xp, Xo]); on = np.r_[np.ones(len(Xp), bool), np.zeros(len(Xo), bool)]
    xi = np.r_[np.deg2rad([0.5, -0.4, 1.2]), 0.004, -0.002, 0.001]
    rays = X / X[:, 2:3]
    assert np.allclose(apl.linearised_prediction(X, on, rays, n, xi, 1.0), xi, atol=1e-12)
    # plane points only, s = 0: the in-plane motion is lost, the plane's own pose is kept
    xp = apl.linearised_prediction(Xp, np.ones(len(Xp), bool), Xp / Xp[:, 2:3], n, xi, 0.0)
    assert abs(xp[:3] @ n) < 0.05 * abs(xi[:3] @ n)         # yaw about the normal vanishes
    tilt = xi[:3] - (xi[:3] @ n) * n
    assert np.allclose(xp[:3] - (xp[:3] @ n) * n, tilt, atol=0.1 * np.linalg.norm(tilt))


def test_bootstrap_ci_brackets_median():
    rng = np.random.default_rng(6)
    v = rng.normal(0.9, 0.1, 2000)
    e, lo, hi = apl.bootstrap_ci(v, n_boot=200)
    assert lo < e < hi and abs(e - 0.9) < 0.02
    e2, lo2, hi2 = apl.bootstrap_ci(v, n_boot=200, groups=np.repeat(np.arange(200), 10))
    assert lo2 < e2 < hi2


def test_motion_ratios_of_scaled_trajectory():
    n = 90
    T = np.repeat(np.eye(4)[None], n, axis=0)
    ang = np.linspace(0, 1.0, n)
    T[:, :3, :3] = Rotation.from_rotvec(ang[:, None] * [0, 0, 1.0]).as_matrix()
    T[:, :3, 3] = np.c_[0.3 * np.sin(ang), 0.3 * (1 - np.cos(ang)), np.zeros(n)]
    T2 = T.copy()
    T2[:, :3, :3] = Rotation.from_rotvec(0.8 * ang[:, None] * [0, 0, 1.0]).as_matrix()
    rr, pr = apl.motion_ratios(T2, T)
    assert abs(rr - 0.8) < 1e-6 and abs(pr - 1.0) < 1e-9
