"""Why tracked points on the table plane lag, and why that shortens rotation (plane-lag analysis).

Usage (from the repository root)::

    python scripts/analyze_plane_lag.py cap02_tabletop1 [cap03_tabletop2 ...]
        [--segment full] [--trackers online,offline,tapir,locotrack] [--no-figures]

Writes ``results/<capture>/plane_lag/``: CSV tables, PNG figures and ``plane_lag.md``.
The write-up is ``notes/plane_lag.md``.

What is measured (everything is deterministic: fixed seeds, no model inference):

1. *Plane and 2D prediction.* For every frame the dominant plane is fitted (RANSAC, 6 mm,
   then least squares on the inliers) to the 3D points the default pipeline uses. With the
   ARKit relative motion ``X_b = R X_a + t`` the plane ``n.X_a = d`` induces the homography
   ``H_ab = K_b (R + t n^T / d) K_a^-1``. A plane point tracked at ``p_a`` should be at
   ``H_ab p_a`` in frame b: a pure 2D prediction that uses no per-pixel depth. The
   predicted flow splits into a rotational part (``K_b R K_a^-1``, the flow of a point at
   infinity) and the translational remainder.
2. *Lag.* For a point pair (a, b = a + gap) with predicted flow ``f_p`` and tracked flow
   ``f_o``: ``along = f_o.f_p / |f_p|^2`` (1 = moves as the surface; 0 = does not move)
   and ``across = (f_p x f_o) / |f_p|^2``. A per-pair two-factor fit
   ``f_o = alpha f_rot + beta f_trans`` over the plane points tells whether the tracks
   under-report the whole motion (alpha = beta < 1) or only its translational part
   (alpha = 1, beta < 1: the signature of a reflection of a distant light).
3. *Image evidence at the tracked pixel (frame a).* Shi-Tomasi score (minimum eigenvalue of
   the structure tensor) at the tracker's 384x512 input and at full resolution, local
   contrast, and the low-pass saturation / luminance of the table, from which a
   specular-sheen index and a shadow index are derived.
4. *Q2 experiments.* (i) Synthetic: real lifted 3D points, real plane membership, real
   ARKit keyframe motions; plane points are re-lifted at a lagging pixel
   ``p_a + s (p_b - p_a)`` (intersected with the plane, as LiDAR sampling does) and the
   pipeline's solver and keyframe chaining are run; (ii) real tracks with only the plane
   points' pixels replaced by homography-consistent ones; (iii) real tracks with the
   plane points' displacement per solved pair scaled by s.
"""
from __future__ import annotations

import argparse
import copy
import sys
import time
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

PLANE_TOL = 0.006          # m, plane membership (as in the earlier verification)
MIN_FLOW = 3.0             # px, pairs with smaller predicted flow are not used for ratios
MODEL_HW = (384, 512)      # tracker input resolution
TRACKER_FILES = {"online": "tracks.npz", "offline": "tracks_cotracker3_offline.npz",
                 "tapir": "tracks_tapir.npz", "locotrack": "tracks_locotrack.npz"}


# --------------------------------------------------------------------------- geometry
def fit_plane(X: np.ndarray, rng: np.random.Generator, thresh: float = PLANE_TOL,
              iters: int = 200) -> tuple[np.ndarray, float, np.ndarray]:
    """Dominant plane of points X (P,3): ``(n, d, inliers)`` with ``n.X = d`` and d > 0.

    RANSAC on 3-point samples (most inliers within ``thresh``), then a least-squares
    refit (SVD) on the inliers and the inlier set recomputed once.
    """
    X = np.asarray(X, float)
    if len(X) < 3:
        raise ValueError("need at least 3 points")
    best, best_count = None, -1
    for _ in range(iters):
        p = X[rng.choice(len(X), 3, replace=False)]
        n = np.cross(p[1] - p[0], p[2] - p[0])
        norm = np.linalg.norm(n)
        if norm < 1e-12:
            continue
        n = n / norm
        count = int((np.abs((X - p[0]) @ n) < thresh).sum())
        if count > best_count:
            best, best_count = (n, float(n @ p[0])), count
    if best is None:
        raise ValueError("degenerate points")
    n, d = best
    inl = np.abs(X @ n - d) < thresh
    if inl.sum() >= 3:
        c = X[inl].mean(0)
        n = np.linalg.svd(X[inl] - c)[2][2]
        d = float(n @ c)
    if d < 0:
        n, d = -n, -d
    return n, d, np.abs(X @ n - d) < thresh


def relative_motion(T_wc: np.ndarray, a: int, b: int) -> np.ndarray:
    """``T_ab`` with ``X_b = R X_a + t`` (camera-frame points) from camera-to-world poses."""
    return np.linalg.inv(T_wc[b]) @ T_wc[a]


def plane_homography(K_a, K_b, T_ab, n, d) -> np.ndarray:
    """Homography of the plane ``n.X_a = d`` (camera a) from image a to image b."""
    R, t = T_ab[:3, :3], T_ab[:3, 3]
    return K_b @ (R + np.outer(t, n) / d) @ np.linalg.inv(K_a)


def apply_h(H: np.ndarray, uv: np.ndarray) -> np.ndarray:
    uv = np.asarray(uv, float).reshape(-1, 2)
    q = np.c_[uv, np.ones(len(uv))] @ H.T
    return q[:, :2] / q[:, 2:3]


def predicted_flows(uv_a, K_a, K_b, T_ab, n, d) -> tuple[np.ndarray, np.ndarray]:
    """``(f_pred, f_rot)``: plane-induced flow and its rotational part at pixels uv_a."""
    uv_a = np.asarray(uv_a, float).reshape(-1, 2)
    f_pred = apply_h(plane_homography(K_a, K_b, T_ab, n, d), uv_a) - uv_a
    f_rot = apply_h(K_b @ T_ab[:3, :3] @ np.linalg.inv(K_a), uv_a) - uv_a
    return f_pred, f_rot


def lag_components(f_obs, f_pred) -> tuple[np.ndarray, np.ndarray]:
    """Per point ``(along, across)``: tracked flow in units of the predicted flow."""
    f_obs, f_pred = np.asarray(f_obs, float), np.asarray(f_pred, float)
    n2 = np.maximum((f_pred ** 2).sum(1), 1e-12)
    along = (f_obs * f_pred).sum(1) / n2
    across = (f_pred[:, 0] * f_obs[:, 1] - f_pred[:, 1] * f_obs[:, 0]) / n2
    return along, across


def pooled_ratio(f_obs, f_pred) -> float:
    """Least-squares factor s in ``f_obs = s f_pred`` (pooled over points)."""
    f_obs, f_pred = np.asarray(f_obs, float), np.asarray(f_pred, float)
    return float((f_obs * f_pred).sum() / max((f_pred ** 2).sum(), 1e-12))


def two_factor_fit(f_obs, f_rot, f_trans) -> tuple[float, float]:
    """Least squares ``f_obs = alpha f_rot + beta f_trans`` over 2D vectors."""
    A = np.stack([np.asarray(f_rot, float).ravel(), np.asarray(f_trans, float).ravel()], 1)
    sol, *_ = np.linalg.lstsq(A, np.asarray(f_obs, float).ravel(), rcond=None)
    return float(sol[0]), float(sol[1])


def lift_on_plane(uv, K, n, d) -> np.ndarray:
    """Intersect the rays of pixels uv with the plane ``n.X = d`` (camera frame)."""
    uv = np.asarray(uv, float).reshape(-1, 2)
    rays = np.c_[uv, np.ones(len(uv))] @ np.linalg.inv(K).T
    return rays * (d / (rays @ n))[:, None]


def bootstrap_ci(values, stat=np.median, n_boot=1000, seed=0, groups=None) -> tuple[float, float, float]:
    """``(estimate, lo, hi)``: 95 % percentile bootstrap. With ``groups`` (one label per
    value, e.g. the track id) whole groups are resampled (cluster bootstrap)."""
    values = np.asarray(values, float)
    if len(values) == 0:
        return np.nan, np.nan, np.nan
    rng = np.random.default_rng(seed)
    est = float(stat(values))
    if groups is None:
        idx = rng.integers(0, len(values), (n_boot, len(values)))
        boots = np.array([stat(values[i]) for i in idx])
    else:
        labels, inv = np.unique(groups, return_inverse=True)
        members = np.split(np.argsort(inv, kind="stable"), np.cumsum(np.bincount(inv))[:-1])
        boots = []
        for _ in range(n_boot):
            pick = rng.integers(0, len(labels), len(labels))
            boots.append(stat(values[np.concatenate([members[k] for k in pick])]))
        boots = np.array(boots)
    lo, hi = np.percentile(boots, [2.5, 97.5])
    return est, float(lo), float(hi)


# --------------------------------------------------------------------------- data
def load_run(capture: str, segment: str = "full", tracks_file: str = "tracks.npz", data=None):
    """Load a segment with the given tracks file; lift and filter as the default pipeline.

    Returns ``(data, lifted, valid)``. No chaining (that is done where it is needed).
    """
    from dtp import filters, pipeline
    from dtp.geometry import lift_tracks
    from dtp.tracks import load_tracks
    if data is None:
        data = pipeline.load_segment(capture, segment)
    if tracks_file != "tracks.npz":
        data = copy.copy(data)
        data.tracks = load_tracks(_cache_path(capture, segment, tracks_file))
    cfg = pipeline.resolve_config(pipeline.load_config(), data.capture_cfg)
    lifted = lift_tracks(data.tracks, data.depth, data.K_depth, data.K_rgb, data.conf,
                         data.K_conf, sampling=cfg["depth"]["sampling"])
    valid = filters.combine(data.tracks, lifted, cfg["filters"])
    return data, lifted, valid


def _cache_path(capture, segment, name):
    from dtp import io
    return io.cache_dir(capture, segment) / name


def frame_planes(X: np.ndarray, valid: np.ndarray, seed: int = 0) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Per-frame dominant plane of the used points: ``(normals (N,3), d (N,), on (N,P))``."""
    rng = np.random.default_rng(seed)
    N, P = valid.shape
    normals, ds, on = np.full((N, 3), np.nan), np.full(N, np.nan), np.zeros((N, P), bool)
    for i in range(N):
        idx = np.flatnonzero(valid[i])
        if len(idx) < 30:
            continue
        n, d, _ = fit_plane(X[i, idx], rng)
        normals[i], ds[i] = n, d
        on[i, idx] = np.abs(X[i, idx] @ n - d) < PLANE_TOL
    return normals, ds, on


def measure_pairs(data, lifted, valid, normals, ds, on, gap: int = 5, step: int = 1,
                  frames: np.ndarray | None = None) -> dict:
    """Per-observation lag records for pairs (a, a + gap) of points used in both frames.

    Returns a dict of equal-length arrays: ``a, b, pid, age, query, on, z, uv_a, uv_b,
    f_obs, f_pred, f_rot, f_lidar`` (flow predicted from the lifted LiDAR point instead of
    the plane, the earlier verification's test). Plane membership is decided in frame a.
    """
    uv = data.tracks.uv.astype(float)
    T, K = data.T_wc_arkit, data.K_rgb
    N = len(T)
    rec = {k: [] for k in ("a", "b", "pid", "age", "on", "z", "uv_a", "uv_b", "f_obs", "f_pred",
                           "f_rot", "f_lidar")}
    starts = range(0, N - gap, step) if frames is None else frames
    for a in starts:
        b = a + gap
        if b >= N or not np.isfinite(ds[a]):
            continue
        sh = np.flatnonzero(valid[a] & valid[b])
        if len(sh) == 0:
            continue
        Tab = relative_motion(T, a, b)
        pa, pb = uv[a, sh], uv[b, sh]
        f_pred, f_rot = predicted_flows(pa, K[a], K[b], Tab, normals[a], ds[a])
        Xb = lifted.X[a, sh] @ Tab[:3, :3].T + Tab[:3, 3]
        f_lidar = Xb[:, :2] / Xb[:, 2:3] * np.diag(K[b])[:2] + K[b][:2, 2] - pa
        rec["a"].append(np.full(len(sh), a)); rec["b"].append(np.full(len(sh), b))
        rec["pid"].append(sh); rec["age"].append(a - data.tracks.query_frame[sh])
        rec["on"].append(on[a, sh]); rec["z"].append(lifted.X[a, sh, 2])
        rec["uv_a"].append(pa); rec["uv_b"].append(pb); rec["f_obs"].append(pb - pa)
        rec["f_pred"].append(f_pred); rec["f_rot"].append(f_rot); rec["f_lidar"].append(f_lidar)
    out = {k: np.concatenate(v) for k, v in rec.items()}
    out["along"], out["across"] = lag_components(out["f_obs"], out["f_pred"])
    out["fmag"] = np.linalg.norm(out["f_pred"], axis=1)
    return out


# --------------------------------------------------------------------------- image evidence
FEATURES = ("st_model", "st_full", "contrast", "sat_lp", "lum_lp", "glint", "st_ctx", "dist_struct")
STRUCT_THRESH = 1e-4  # Shi-Tomasi score (384x512, grey in [0,1]) taken as "strong structure"


def _sample(img: np.ndarray, uv: np.ndarray) -> np.ndarray:
    """Bilinear sample of a single-channel float image at pixels uv (P,2); NaN outside."""
    import cv2
    h, w = img.shape
    out = np.full(len(uv), np.nan, np.float32)
    ok = np.isfinite(uv).all(1) & (uv[:, 0] >= 0) & (uv[:, 0] <= w - 1) & (uv[:, 1] >= 0) & (uv[:, 1] <= h - 1)
    if ok.any():
        m = uv[ok].astype(np.float32)
        out[ok] = cv2.remap(img.astype(np.float32), m[:, 0].reshape(-1, 1), m[:, 1].reshape(-1, 1),
                            cv2.INTER_LINEAR).ravel()
    return out


def feature_maps(rgb: np.ndarray) -> dict:
    """Image-structure maps of one full-resolution RGB frame (uint8).

    ``st_model``: minimum eigenvalue of the structure tensor (Shi-Tomasi score) of the grey
    image resized to the tracker's 384x512 input (area resize), 5x5 window; ``st_full``: the
    same at full resolution with a 19x19 window (the same footprint); ``contrast``: grey std
    in a 9x9 window at 384x512; ``sat_lp`` / ``lum_lp``: HSV saturation and value low-passed
    (Gaussian, sigma 24 full-res px); ``glint``: mean positive part of value minus its local
    blur (sigma 6 px) in a 19x19 window at full resolution (small bright specks);
    ``st_ctx``: mean Shi-Tomasi score in a 31x31 window at 384x512 (about 116 full-res px,
    the neighbourhood a tracker's correlation pyramid sees); ``dist_struct``: distance in
    384x512 pixels to the nearest pixel whose score exceeds ``STRUCT_THRESH``.
    Grey levels are in [0, 1]. Each map is returned with the scale factor to full-res pixels.
    """
    import cv2
    H, W = rgb.shape[:2]
    grey = cv2.cvtColor(rgb, cv2.COLOR_RGB2GRAY).astype(np.float32) / 255.0
    small = cv2.resize(grey, (MODEL_HW[1], MODEL_HW[0]), interpolation=cv2.INTER_AREA)
    st_model = cv2.cornerMinEigenVal(small, 5, 3)
    st_full = cv2.cornerMinEigenVal(grey, 19, 3)
    mu = cv2.blur(small, (9, 9)); mu2 = cv2.blur(small * small, (9, 9))
    contrast = np.sqrt(np.maximum(mu2 - mu * mu, 0))
    hsv = cv2.cvtColor(cv2.resize(rgb, (640, 480), interpolation=cv2.INTER_AREA), cv2.COLOR_RGB2HSV).astype(np.float32) / 255.0
    sat_lp = cv2.GaussianBlur(hsv[..., 1], (0, 0), 8)
    lum_lp = cv2.GaussianBlur(hsv[..., 2], (0, 0), 8)
    val = rgb.max(2).astype(np.float32) / 255.0
    glint = cv2.blur(np.maximum(val - cv2.GaussianBlur(val, (0, 0), 6), 0), (19, 19))
    st_ctx = cv2.blur(st_model, (31, 31))
    dist = cv2.distanceTransform((st_model <= STRUCT_THRESH).astype(np.uint8), cv2.DIST_L2, 5)
    return {"st_model": (st_model, MODEL_HW[1] / W), "st_full": (st_full, 1.0),
            "contrast": (contrast, MODEL_HW[1] / W), "sat_lp": (sat_lp, 640 / W),
            "lum_lp": (lum_lp, 640 / W), "glint": (glint, 1.0),
            "st_ctx": (st_ctx, MODEL_HW[1] / W), "dist_struct": (dist, MODEL_HW[1] / W)}


def sample_features(maps: dict, uv: np.ndarray) -> dict:
    """Sample every map at full-resolution pixels uv (P,2) (pixel-centre convention)."""
    out = {}
    for name, (img, s) in maps.items():
        out[name] = _sample(img, (uv + 0.5) * s - 0.5)
    return out


def image_features(data, uv_list: list[np.ndarray], frames: np.ndarray | None = None,
                   verbose: bool = False) -> list[dict]:
    """Features (N,P) float32 per tracker in ``uv_list`` at the tracked pixel of each frame.

    Frames are decoded once, in order; frames not in ``frames`` stay NaN.
    """
    N = len(data.frame_idx)
    frames = np.arange(N) if frames is None else np.unique(frames)
    out = [{f: np.full(uv.shape[:2], np.nan, np.float32) for f in FEATURES} for uv in uv_list]
    t0 = time.time()
    for k, i in enumerate(frames):
        maps = feature_maps(data.rgb[int(i)])
        for o, uv in zip(out, uv_list):
            for f, v in sample_features(maps, uv[i].astype(float)).items():
                o[f][i] = v
        if verbose and k % 100 == 0:
            print(f"    features: frame {i} ({time.time() - t0:.0f} s)", flush=True)
    return out


# --------------------------------------------------------------------------- Q2: rotation vs translation
def motion_ratios(T_est: np.ndarray, T_ref: np.ndarray, window: int = 30) -> tuple[float, float]:
    """``(rotation ratio, path ratio)`` over ``window``-frame windows (estimate / reference),
    as in the earlier verification: summed rotation angles and summed chord lengths."""
    def ang(R):
        return np.degrees(np.arccos(np.clip((np.trace(R) - 1) / 2, -1, 1)))
    n = len(T_ref)
    rot_e = sum(ang(relative_motion(T_est, i, i + window)[:3, :3]) for i in range(n - window))
    rot_r = sum(ang(relative_motion(T_ref, i, i + window)[:3, :3]) for i in range(n - window))
    ch_e = np.linalg.norm(T_est[window:, :3, 3] - T_est[:-window, :3, 3], axis=1).sum()
    ch_r = np.linalg.norm(T_ref[window:, :3, 3] - T_ref[:-window, :3, 3], axis=1).sum()
    return float(rot_e / rot_r), float(ch_e / ch_r)


def chain_pairs(pair_points, n_frames: int, solver: dict, kf_step: int = 5):
    """Keyframe chaining (as ``dtp.chaining.chain``) from per-pair point sets.

    ``pair_points(a, b) -> (Xa, Xb) or None``. A failed pair holds the previous pose
    (failures are counted; none are expected in these experiments).
    """
    from dtp.chaining import pair_list
    from dtp.solvers import solve_pair
    T_wc = np.repeat(np.eye(4)[None], n_frames, axis=0)
    failed = 0
    for a, b in pair_list(n_frames, "keyframe", kf_step):
        pts = pair_points(a, b)
        try:
            if pts is None or len(pts[0]) < max(3, solver.get("min_inliers", 6)):
                raise ValueError("too few points")
            T_ab, _ = solve_pair(pts[0], pts[1], **solver)
            T_wc[b] = T_wc[a] @ np.linalg.inv(T_ab)
        except (ValueError, RuntimeError, np.linalg.LinAlgError):
            T_wc[b] = T_wc[b - 1]
            failed += 1
    return T_wc, failed


def synthetic_points(X_a, on_a, K_a, K_b, T_ab, n, d, s: float, beta: float | None = None):
    """Exact frame-b points of a pair plus the lagged plane points the pipeline would lift.

    Off-plane points move rigidly (``X_b = R X_a + t``). Plane points are projected,
    their image displacement is scaled by ``s`` (or, with ``beta``, only the translational
    part of the flow is scaled by ``beta``), and the lagging pixel is lifted onto the plane
    in frame b, as LiDAR depth sampled at that pixel would do.
    """
    from dtp.geometry import project
    R, t = T_ab[:3, :3], T_ab[:3, 3]
    X_b = X_a @ R.T + t
    out = X_b.copy()
    if on_a.any():
        Xp = X_a[on_a]
        p_a, _ = project(Xp, K_a)
        p_b, _ = project(X_b[on_a], K_b)
        if beta is None:
            p_lag = p_a + s * (p_b - p_a)
        else:
            p_rot = apply_h(K_b @ R @ np.linalg.inv(K_a), p_a)
            p_lag = p_rot + beta * (p_b - p_rot)
        n_b = R @ n
        d_b = d + n_b @ t
        out[on_a] = lift_on_plane(p_lag, K_b, n_b, d_b)
    return out


def synthetic_experiment(data, lifted, valid, normals, ds, on, s: float, plane_frac: float | None = None,
                         beta: float | None = None, solver: dict | None = None, seed: int = 0):
    """Q2 synthetic run on real geometry; returns ``(rotation ratio, path ratio, plane share, failed)``.

    Real lifted points (frame a), real plane membership, real ARKit keyframe motions; with
    ``plane_frac`` plane or off-plane points are randomly dropped per pair to reach that share.
    """
    from dtp import pipeline
    solver = solver or pipeline.load_config()["solver"]
    rng = np.random.default_rng(seed)
    T, K = data.T_wc_arkit, data.K_rgb
    shares = []

    def pts(a, b):
        sh = np.flatnonzero(valid[a] & valid[b])
        if len(sh) < 10 or not np.isfinite(ds[a]):
            return None
        o = on[a, sh]
        if plane_frac is not None:
            n_on, n_off = o.sum(), (~o).sum()
            keep = np.ones(len(sh), bool)
            if n_on / len(sh) > plane_frac and n_on > 0:     # drop plane points
                want = int(round(plane_frac / (1 - plane_frac) * n_off))
                drop = rng.choice(np.flatnonzero(o), max(n_on - want, 0), replace=False)
                keep[drop] = False
            elif n_off > 0:                                   # drop off-plane points
                want = int(round((1 - plane_frac) / plane_frac * n_on)) if plane_frac > 0 else n_off
                drop = rng.choice(np.flatnonzero(~o), max(n_off - want, 0), replace=False)
                keep[drop] = False
            sh, o = sh[keep], o[keep]
        shares.append(o.mean())
        X_a = lifted.X[a, sh]
        return X_a, synthetic_points(X_a, o, K[a], K[b], relative_motion(T, a, b), normals[a], ds[a], s, beta)

    T_est, failed = chain_pairs(pts, len(T), solver)
    rr, pr = motion_ratios(T_est, T)
    return rr, pr, float(np.mean(shares)), failed


def linearised_prediction(X, on, rays, n, xi, s: float) -> np.ndarray:
    """Small-motion least-squares answer of a rigid fit to lagged points.

    ``xi = (omega, t)`` is the true twist (``X_b = X_a + omega x X_a + t``). Plane points
    report ``d_i = u_i - (1 - s) P_i u_i`` where ``P_i = I - r_i n^T / (n.r_i)`` projects
    along the viewing ray r_i onto the plane (the visible, in-plane part of the
    displacement is scaled by s, the part along the ray is kept by the depth). Returns
    the recovered twist ``(M^-1) sum J_i^T A_i J_i xi`` with ``J_i = [-[X_i]x, I]``.
    """
    X, on, rays = np.asarray(X, float), np.asarray(on, bool), np.asarray(rays, float)
    P_ = len(X)
    J = np.zeros((P_, 3, 6))
    J[:, 0, 1], J[:, 0, 2] = X[:, 2], -X[:, 1]
    J[:, 1, 0], J[:, 1, 2] = -X[:, 2], X[:, 0]
    J[:, 2, 0], J[:, 2, 1] = X[:, 1], -X[:, 0]
    J[:, :, 3:] = np.eye(3)
    A = np.repeat(np.eye(3)[None], P_, axis=0)
    if on.any():
        r = rays[on]
        Pm = np.eye(3)[None] - r[:, :, None] * n[None, None, :] / (r @ n)[:, None, None]
        A[on] = np.eye(3)[None] - (1 - s) * Pm
    M = np.einsum("pij,pik->jk", J, J)
    rhs = np.einsum("pij,pik,pkl,l->j", J, A, J, xi)
    return np.linalg.solve(M, rhs)


def real_pair_points(data, lifted, valid, normals, ds, on, mode: str = "real", s: float = 1.0):
    """Per-pair point sets from the real tracks for ``chain_pairs``.

    ``mode``: ``"real"`` (the pipeline's own lifted points), ``"plane_homography"`` (plane
    points' frame-b pixel replaced by ``H_ab p_a``, off-plane points keep the tracker's
    pixel), ``"plane_scaled"`` (plane points' frame-b pixel ``p_a + s (p_b - p_a)`` from
    their real tracked displacement), ``"all_predicted"`` (every point's frame-b pixel
    predicted: plane points by the homography, off-plane points by LiDAR + ARKit).
    Modified pixels are lifted with the LiDAR depth of frame b exactly as the pipeline
    does (bilinear, invalid if a neighbour is missing); plane membership is decided in
    frame a. Returns a function ``(a, b) -> (Xa, Xb) | None``.
    """
    from dtp.geometry import project, sample_depth, unproject, map_uv
    uv = data.tracks.uv.astype(float)
    T, K = data.T_wc_arkit, data.K_rgb

    def lift(b, pix):
        z = sample_depth(data.depth[b], map_uv(pix, K[b], data.K_depth[b]))
        return unproject(pix, z, K[b])

    def pts(a, b):
        sh = np.flatnonzero(valid[a] & valid[b])
        if len(sh) == 0:
            return None
        Xa, Xb = lifted.X[a, sh].astype(float), lifted.X[b, sh].astype(float)
        if mode == "real" or not np.isfinite(ds[a]):
            return Xa, Xb
        o = on[a, sh]
        pa, pb = uv[a, sh], uv[b, sh]
        Tab = relative_motion(T, a, b)
        new = pb.copy()
        if mode in ("plane_homography", "all_predicted"):
            new[o] = apply_h(plane_homography(K[a], K[b], Tab, normals[a], ds[a]), pa[o])
        elif mode == "plane_scaled":
            new[o] = pa[o] + s * (pb[o] - pa[o])
        else:
            raise ValueError(mode)
        change = o.copy()
        if mode == "all_predicted":
            q, _ = project(Xa[~o] @ Tab[:3, :3].T + Tab[:3, 3], K[b])
            new[~o] = q
            change[:] = True
        Xb = Xb.copy()
        Xb[change] = lift(b, new[change])
        keep = np.isfinite(Xb).all(1) & (Xb[:, 2] > 0)
        return Xa[keep], Xb[keep]
    return pts


def yaw_tilt_split(T_est, T_ref, normals, ds, step: int = 5) -> dict:
    """Ratios (estimate / reference, summed over ``step``-frame keyframe steps) of the rotation
    about the plane normal (yaw), the rest of the rotation (tilt), and the camera step
    parallel and normal to the plane."""
    from scipy.spatial.transform import Rotation
    acc = np.zeros((2, 4))
    for a in range(0, len(T_ref) - step, step):
        if not np.isfinite(ds[a]):
            continue
        n = normals[a]
        for j, T in enumerate((T_est, T_ref)):
            R = relative_motion(T, a, a + step)
            w = Rotation.from_matrix(R[:3, :3]).as_rotvec()
            C = -R[:3, :3].T @ R[:3, 3]
            acc[j] += [abs(w @ n), np.linalg.norm(w - (w @ n) * n),
                       np.linalg.norm(C - (C @ n) * n), abs(C @ n)]
    r = acc[0] / acc[1]
    return dict(yaw=r[0], tilt=r[1], step_inplane=r[2], step_normal=r[3])


def step_error_split(pts_fn, T_ref, solver, step: int = 5) -> dict:
    """Exact split of each step's camera-centre error (pairs (a, a+step), a multiple of step).

    With Kabsch on the inliers, the camera-b centre in frame a is ``C = mu_a - R^T mu_b``
    (mu = inlier centroids), so ``C' - C = -R'^T (mu_b' - mu_b) - (R'^T - R^T) mu_b``: a
    centroid term and a rotation-times-lever-arm term. Returned as sums projected on the
    true step direction and as magnitudes, in units of the summed true step length.
    """
    from dtp.solvers import solve_pair
    from scipy.spatial.transform import Rotation
    S = np.zeros(8)
    for a in range(0, len(T_ref) - step, step):
        b = a + step
        p = pts_fn(a, b)
        if p is None or len(p[0]) < 10:
            continue
        Xa, Xb = p
        T_ab, inl = solve_pair(Xa, Xb, **solver)
        Rt = relative_motion(T_ref, a, b)
        R, t, Rp = Rt[:3, :3], Rt[:3, 3], T_ab[:3, :3]
        mua = Xa[inl].mean(0)
        mub_true = mua @ R.T + t
        C, Cp = -R.T @ t, -Rp.T @ T_ab[:3, 3]
        A_ = -Rp.T @ (Xb[inl].mean(0) - mub_true)
        B_ = -(Rp.T - R.T) @ mub_true
        u = C / np.linalg.norm(C)
        S += [np.linalg.norm(C), np.linalg.norm(Cp), A_ @ u, B_ @ u, np.linalg.norm(A_), np.linalg.norm(B_),
              np.linalg.norm(Rotation.from_matrix(R).as_rotvec()), np.linalg.norm(Rotation.from_matrix(Rp).as_rotvec())]
    return dict(rotation_ratio=S[7] / S[6], step_ratio=S[1] / S[0], centroid_term_along=S[2] / S[0],
                rotation_lever_term_along=S[3] / S[0], centroid_term_abs=S[4] / S[0],
                rotation_lever_term_abs=S[5] / S[0])


# --------------------------------------------------------------------------- appearance tests
def appearance_cost_curves(data, m: dict, fpred: np.ndarray, sel: np.ndarray, every: int = 15,
                           radius: int = 30) -> np.ndarray:
    """Patch cost of frame b around ``p_a + s f`` against frame a around ``p_a``.

    For each selected record (pairs a = 0, every, 2 every, ...): s = 0, 0.5, 1, 1.5, 2 along
    the predicted flow f, and s = 1 offset by +-0.5 |f| across it. Window (2 radius + 1)^2
    full-resolution pixels, grey in [0, 1]. Returns (n, 2 + 14): record index, frame a,
    then (SSD, mean-removed SSD) for each of the 7 positions. A surface that keeps its
    appearance and moves with the predicted flow gives costs symmetric about s = 1.
    """
    import cv2
    S_ = (0.0, 0.5, 1.0, 1.5, 2.0)
    H, W = data.rgb.hw
    rows = []
    for a in range(0, len(data.frame_idx) - 5, every):
        idx = np.flatnonzero(sel & (m["a"] == a))
        if len(idx) == 0:
            continue
        b = int(m["b"][idx[0]])
        Ia = cv2.cvtColor(data.rgb[a], cv2.COLOR_RGB2GRAY).astype(np.float32) / 255
        Ib = cv2.cvtColor(data.rgb[b], cv2.COLOR_RGB2GRAY).astype(np.float32) / 255
        for k in idx:
            pa, f = m["uv_a"][k], fpred[k]
            perp = np.array([-f[1], f[0]])
            pts = [pa + s * f for s in S_] + [pa + f + 0.5 * perp, pa + f - 0.5 * perp]
            P = np.array(pts)
            if P.min() < radius + 10 or (P[:, 0] > W - radius - 10).any() or (P[:, 1] > H - radius - 10).any():
                continue
            ref = cv2.getRectSubPix(Ia, (2 * radius + 1,) * 2, (float(pa[0]), float(pa[1])))
            c = []
            for q in pts:
                d = cv2.getRectSubPix(Ib, (2 * radius + 1,) * 2, (float(q[0]), float(q[1]))) - ref
                c += [float((d ** 2).mean()), float(((d - d.mean()) ** 2).mean())]
            rows.append([k, a] + c)
    return np.array(rows) if rows else np.zeros((0, 16))


# --------------------------------------------------------------------------- analysis driver
def _groups(m, X_a):
    """0 = table plane, 1 = objects (above the plane), 2 = background (behind / below), -1 = other."""
    sd = (X_a * m["normals"][m["a"]]).sum(1) - m["ds"][m["a"]]
    return np.where(m["on"], 0, np.where(sd < -PLANE_TOL, 1, np.where(sd > PLANE_TOL, 2, -1)))


GROUP_NAMES = {0: "table", 1: "objects", 2: "background"}
DIST_BINS = ((0, 2), (2, 5), (5, 10), (10, 20), (20, 40), (40, 1e9))


def _ci_row(values, groups, n_boot=200):
    if len(values) < 50:
        return dict(n=len(values), median=np.nan, ci_lo=np.nan, ci_hi=np.nan, frac_below_0_8=np.nan)
    e, lo, hi = bootstrap_ci(values, groups=groups, n_boot=n_boot)
    return dict(n=len(values), median=e, ci_lo=lo, ci_hi=hi, frac_below_0_8=float(np.mean(values < 0.8)))


def write_csv(path: Path, rows: list[dict]):
    import csv
    if not rows:
        return
    keys = list(rows[0].keys())
    for r in rows[1:]:
        keys += [k for k in r if k not in keys]
    with open(path, "w", newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=keys)
        w.writeheader()
        for r in rows:
            w.writerow({k: (f"{v:.6g}" if isinstance(v, (float, np.floating)) else v) for k, v in r.items()})


def analyze(capture: str, segment: str = "full", trackers=("online", "offline", "tapir", "locotrack"),
            figures: bool = True, out: Path | None = None, verbose: bool = True) -> dict:
    """Run every measurement for one capture; write CSVs, figures and ``plane_lag.md``."""
    from dtp import io, pipeline
    t_start = time.time()
    out = out or io.results_dir(capture) / "plane_lag"
    out.mkdir(parents=True, exist_ok=True)
    log = (lambda *a: print(f"[{capture} {time.time() - t_start:6.0f} s]", *a, flush=True)) if verbose else (lambda *a: None)
    base = pipeline.load_segment(capture, segment)
    trackers = [t for t in trackers if (io.cache_dir(capture, segment) / TRACKER_FILES[t]).exists()]
    runs = {}
    for trk in trackers:
        data, lifted, valid = load_run(capture, segment, TRACKER_FILES[trk], data=base)
        normals, ds, on = frame_planes(lifted.X, valid)
        m = measure_pairs(data, lifted, valid, normals, ds, on, gap=5)
        m["normals"], m["ds"] = normals, ds
        X_a = lifted.X[m["a"], m["pid"]].astype(float)
        m["group"] = _groups(m, X_a)
        lidar_along, _ = lag_components(m["f_obs"], m["f_lidar"])
        m["lag"] = np.where(m["on"], m["along"], lidar_along)       # plane: homography; else LiDAR + ARKit
        m["fpred_any"] = np.where(m["on"][:, None], m["f_pred"], m["f_lidar"])
        m["fmag_any"] = np.linalg.norm(m["fpred_any"], axis=1)
        runs[trk] = dict(data=data, lifted=lifted, valid=valid, normals=normals, ds=ds, on=on, m=m)
        log(f"pairs {trk}: {len(m['a'])} records, plane share {m['on'].mean():.3f}")
    feats = image_features(base, [runs[t]["data"].tracks.uv for t in trackers])
    for trk, F in zip(trackers, feats):
        m = runs[trk]["m"]
        runs[trk]["F"] = F
        for k, v in F.items():
            m["F_" + k] = v[m["a"], m["pid"]]
    log("image features done")
    res = {}

    # ---- H6: 2D homography test vs the 3D LiDAR test; lag per group; two-factor fit
    rows = []
    for trk in trackers:
        m = runs[trk]["m"]
        ok = m["fmag_any"] > MIN_FLOW
        for g, name in GROUP_NAMES.items():
            s = ok & (m["group"] == g)
            r = dict(tracker=trk, group=name, share_of_records=float((m["group"] == g).mean()))
            r.update(_ci_row(m["lag"][s], m["pid"][s]))
            r["pooled_ratio"] = pooled_ratio(m["f_obs"][s], m["fpred_any"][s])
            r["median_across"] = float(np.median(m["across"][s])) if g == 0 else np.nan
            r["median_abs_across"] = float(np.median(np.abs(m["across"][s]))) if g == 0 else np.nan
            if g == 0:
                lid, _ = lag_components(m["f_obs"][s], m["f_lidar"][s])
                r["median_lag_lidar_prediction"] = float(np.median(lid))
                r["median_px_homography_vs_lidar"] = float(np.median(np.linalg.norm(m["f_pred"][s] - m["f_lidar"][s], axis=1)))
                fr = m["f_rot"][s]
                r["alpha_rot"], r["beta_trans"] = two_factor_fit(m["f_obs"][s], fr, m["f_pred"][s] - fr)
                d = m["F_dist_struct"][s]
                far = d >= 40
                if far.sum() > 100:
                    r["alpha_rot_far"], r["beta_trans_far"] = two_factor_fit(m["f_obs"][s][far], fr[far], (m["f_pred"][s] - fr)[far])
            rows.append(r)
    write_csv(out / "lag_by_group.csv", rows)
    res["groups"] = rows
    log("group table done")

    # ---- H1: texture at the point (Shi-Tomasi at 384x512), octiles of the online run's used points
    mo = runs[trackers[0]]["m"]
    edges = np.nanpercentile(mo["F_st_model"][mo["fmag_any"] > MIN_FLOW], np.linspace(0, 100, 9))
    edges[0], edges[-1] = -np.inf, np.inf
    rows = []
    for trk in trackers:
        m = runs[trk]["m"]
        ok = (m["fmag_any"] > MIN_FLOW) & np.isfinite(m["F_st_model"])
        for i in range(8):
            b = ok & (m["F_st_model"] > edges[i]) & (m["F_st_model"] <= edges[i + 1])
            for name, s in (("table", b & m["on"]), ("off_plane", b & ~m["on"])):
                r = dict(tracker=trk, group=name, bin=i, st_lo=edges[i], st_hi=edges[i + 1],
                         st_median=float(np.nanmedian(m["F_st_model"][s])) if s.any() else np.nan)
                r.update(_ci_row(m["lag"][s], m["pid"][s]))
                rows.append(r)
    write_csv(out / "lag_vs_texture.csv", rows)
    res["texture"] = rows

    # ---- H4: distance to strong structure; texture-matched gaps; spatial correlation
    rows = []
    for trk in trackers:
        m = runs[trk]["m"]
        ok = (m["fmag_any"] > MIN_FLOW) & np.isfinite(m["F_dist_struct"])
        for g, name in GROUP_NAMES.items():
            for lo, hi in DIST_BINS:
                s = ok & (m["group"] == g) & (m["F_dist_struct"] >= lo) & (m["F_dist_struct"] < hi)
                r = dict(tracker=trk, group=name, dist_lo=lo, dist_hi=hi)
                r.update(_ci_row(m["lag"][s], m["pid"][s]))
                rows.append(r)
    write_csv(out / "lag_vs_structure_distance.csv", rows)
    res["structure"] = rows

    rows = []
    for trk in trackers:
        m = runs[trk]["m"]
        ok = (m["fmag_any"] > MIN_FLOW) & np.isfinite(m["F_st_model"]) & np.isfinite(m["F_dist_struct"])
        q = np.nanpercentile(m["F_st_model"][ok & m["on"]], [0, 20, 40, 60, 80, 100])
        q[0], q[-1] = -np.inf, np.inf
        for i in range(5):
            for g, name in GROUP_NAMES.items():
                s = ok & (m["group"] == g) & (m["F_st_model"] > q[i]) & (m["F_st_model"] <= q[i + 1]) & (m["F_dist_struct"] >= 20)
                r = dict(tracker=trk, table_texture_quintile=i, group=name, condition="dist_struct>=20")
                r.update(_ci_row(m["lag"][s], m["pid"][s]))
                rows.append(r)
    write_csv(out / "matched_texture_far.csv", rows)
    res["matched"] = rows

    rows = []
    from scipy.spatial import cKDTree
    from scipy.stats import spearmanr
    for trk in trackers:
        m = runs[trk]["m"]
        ok = (m["fmag_any"] > MIN_FLOW) & np.isfinite(m["F_st_model"]) & np.isfinite(m["F_dist_struct"]) & m["on"]
        cell = np.zeros(len(ok), int)
        for k in ("F_st_model", "F_dist_struct"):
            q = np.nanpercentile(m[k][ok], np.linspace(0, 100, 7))
            cell = cell * 6 + np.clip(np.searchsorted(q[1:-1], m[k], side="right"), 0, 5)
        resid = np.full(len(ok), np.nan)
        for c in np.unique(cell[ok]):
            s = ok & (cell == c)
            resid[s] = m["lag"][s] - np.median(m["lag"][s])
        resid = np.clip(resid, -1, 1)
        rng = np.random.default_rng(0)
        own, nb, shuf = [], [], []
        rings = {r: ([], []) for r in ((0, 30), (30, 60), (60, 120), (120, 250), (250, 500))}
        for a in np.unique(m["a"][ok])[::3]:
            s = np.flatnonzero((m["a"] == a) & ok)
            if len(s) < 40:
                continue
            P = m["uv_a"][s]
            r_ = resid[s] - np.median(resid[s])     # remove the pair's common mode
            _, idx = cKDTree(P).query(P, 9)
            own += list(r_); nb += list(np.median(r_[idx[:, 1:]], 1))
            shuf += list(np.median(r_[rng.integers(0, len(s), (len(s), 8))], 1))
            D = np.linalg.norm(P[:, None] - P[None], axis=2)
            iu = np.triu(np.ones_like(D, bool), 1)
            for (lo, hi), (x, y) in rings.items():
                i, j = np.nonzero((D >= lo) & (D < hi) & iu)
                if len(i) > 3000:
                    k = rng.choice(len(i), 3000, replace=False); i, j = i[k], j[k]
                x += list(r_[i]); y += list(r_[j])
        r = dict(tracker=trk, rho_own_vs_8nn=spearmanr(own, nb)[0], rho_own_vs_random8=spearmanr(own, shuf)[0])
        for (lo, hi), (x, y) in rings.items():
            r[f"corr_{lo}_{hi}px"] = float(np.corrcoef(x, y)[0, 1])
        rows.append(r)
    write_csv(out / "spatial_correlation.csv", rows)
    res["spatial"] = rows
    log("texture / structure / spatial tables done")

    # ---- H2 / H3 / H5 (online tracker): sheen, shade, query-frame category, age, flow magnitude
    m = runs[trackers[0]]["m"]
    ok = (m["fmag_any"] > MIN_FLOW) & np.isfinite(m["F_st_model"])
    P = ok & m["on"]
    N = len(base.frame_idx)
    sat_ref = np.full(N, np.nan); lum_ref = np.full(N, np.nan)
    for a in np.unique(m["a"][P]):
        s = P & (m["a"] == a)
        if s.sum() > 20:
            sat_ref[a] = np.nanpercentile(m["F_sat_lp"][s], 90)
            lum_ref[a] = np.nanmedian(m["F_lum_lp"][s])
    sheen = 1 - m["F_sat_lp"] / sat_ref[m["a"]]
    shade = m["F_lum_lp"] / lum_ref[m["a"]]
    med_st = np.nanmedian(m["F_st_model"][P])
    rows = []
    for lo, hi in ((-1, 0.05), (0.05, 0.15), (0.15, 0.3), (0.3, 1.0)):
        for tn, ts in (("low_texture", m["F_st_model"] < med_st), ("high_texture", m["F_st_model"] >= med_st)):
            s = P & (sheen >= lo) & (sheen < hi) & ts
            r = dict(kind="sheen_index", lo=lo, hi=hi, texture=tn)
            r.update(_ci_row(m["lag"][s], m["pid"][s]))
            rows.append(r)
    for lo, hi in ((0, 0.8), (0.8, 0.9), (0.9, 1.1), (1.1, 9)):
        s = P & (shade >= lo) & (shade < hi)
        r = dict(kind="shade_index", lo=lo, hi=hi, texture="all")
        r.update(_ci_row(m["lag"][s], m["pid"][s]))
        r["st_median"] = float(np.nanmedian(m["F_st_model"][s])) if s.any() else np.nan
        rows.append(r)
    write_csv(out / "lag_vs_sheen_shade.csv", rows)
    res["sheen"] = rows

    # query-frame category (H3) and age
    F0 = runs[trackers[0]]["F"]
    q = base.tracks.query_frame
    st_q = F0["st_model"][q, np.arange(len(q))]
    dist_q = F0["dist_struct"][q, np.arange(len(q))]
    on_q = runs[trackers[0]]["on"][q, np.arange(len(q))]
    rows = []
    used_q = on_q & np.isin(np.arange(len(q)), np.unique(m["pid"][P]))
    rows.append(dict(kind="query_points_on_plane", n=int(used_q.sum()),
                     share_no_structure_within_20px=float(np.mean(dist_q[used_q] >= 20)),
                     share_st_below_struct_thresh=float(np.mean(st_q[used_q] <= STRUCT_THRESH)),
                     median_st_at_query=float(np.nanmedian(st_q[used_q]))))
    cat = np.where(dist_q[m["pid"]] >= 20, "query_far_from_structure", "query_near_structure")
    for c in ("query_near_structure", "query_far_from_structure"):
        for lo, hi in ((0, 5), (5, 30), (30, 120), (120, 400), (400, 10 ** 6)):
            s = P & (cat == c) & (m["age"] >= lo) & (m["age"] < hi)
            r = dict(kind=c, age_lo=lo, age_hi=hi)
            r.update(_ci_row(m["lag"][s], m["pid"][s]))
            rows.append(r)
    write_csv(out / "lag_vs_query_and_age.csv", rows)
    res["age"] = rows

    rows = []
    d0 = runs[trackers[0]]
    for g in (1, 2, 5, 10, 30):
        mg = measure_pairs(d0["data"], d0["lifted"], d0["valid"], d0["normals"], d0["ds"], d0["on"], gap=g, step=2)
        s = (mg["fmag"] > MIN_FLOW) & mg["on"]
        rows.append(dict(kind="gap", gap=g, n=int(s.sum()), median=float(np.median(mg["along"][s])),
                         pooled=pooled_ratio(mg["f_obs"][s], mg["f_pred"][s])))
    for lo, hi in ((3, 8), (8, 15), (15, 30), (30, 60), (60, 1e9)):
        for name, s in (("table", ok & m["on"]), ("off_plane", ok & ~m["on"])):
            s = s & (m["fmag_any"] >= lo) & (m["fmag_any"] < hi)
            rows.append(dict(kind=f"flow_magnitude_{name}", flow_lo=lo, flow_hi=hi, n=int(s.sum()),
                             median=float(np.median(m["lag"][s])) if s.any() else np.nan))
    write_csv(out / "lag_vs_flow_and_gap.csv", rows)
    res["flow"] = rows
    log("sheen / age / flow tables done")

    # ---- appearance asymmetry test (online records, every 15th frame)
    sel = (m["group"] >= 0) & (m["fmag_any"] > 8) & (m["fmag_any"] < 120) & np.isfinite(m["F_dist_struct"])
    R = appearance_cost_curves(base, m, m["fpred_any"], sel)
    rows = []
    if len(R):
        k = R[:, 0].astype(int)
        grp, dist = m["group"][k], m["F_dist_struct"][k]
        for g, name in GROUP_NAMES.items():
            for dn, ds_ in (("far_dist>=20", dist >= 20), ("near_dist<10", dist < 10)):
                s = (grp == g) & ds_
                if s.sum() < 100:
                    continue
                r = dict(group=name, region=dn, n=int(s.sum()), median_lag=float(np.median(m["lag"][k[s]])))
                for kind, o in (("ssd", 0), ("zssd", 1)):
                    C = R[s][:, 2 + o::2]       # s = 0, .5, 1, 1.5, 2, across+, across-
                    r[f"{kind}_P_cost(0.5)<cost(1.5)"] = float(np.mean(C[:, 1] < C[:, 3]))
                    r[f"{kind}_P_cost(0)<cost(2)"] = float(np.mean(C[:, 0] < C[:, 4]))
                    r[f"{kind}_P_surface_position_lowest_of_7"] = float(np.mean(C.argmin(1) == 2))
                    r[f"{kind}_median_cost(0.5)/cost(1.5)"] = float(np.median(C[:, 1] / C[:, 3]))
                rows.append(r)
    write_csv(out / "appearance_asymmetry.csv", rows)
    res["appearance"] = rows
    log("appearance test done")

    # ---- Q2
    solver = pipeline.load_config()["solver"]
    d0 = runs[trackers[0]]
    T_ref = d0["data"].T_wc_arkit
    rows = []
    for s in (1.0, 0.9, 0.8, 0.7, 0.5, 0.3, 0.0):
        rr, pr, share, failed = synthetic_experiment(d0["data"], d0["lifted"], d0["valid"], d0["normals"], d0["ds"], d0["on"], s, solver=solver)
        rows.append(dict(experiment="synthetic_uniform_plane_lag", s=s, rotation_ratio=rr, path_ratio=pr, plane_share=share, failed=failed))
    for beta in (0.0, 0.5):
        rr, pr, share, failed = synthetic_experiment(d0["data"], d0["lifted"], d0["valid"], d0["normals"], d0["ds"], d0["on"], 1.0, beta=beta, solver=solver)
        rows.append(dict(experiment="synthetic_translational_flow_only_scaled", s=beta, rotation_ratio=rr, path_ratio=pr, plane_share=share, failed=failed))
    for frac in (0.3, 0.8):
        rr, pr, share, failed = synthetic_experiment(d0["data"], d0["lifted"], d0["valid"], d0["normals"], d0["ds"], d0["on"], 0.5, plane_frac=frac, solver=solver)
        rows.append(dict(experiment=f"synthetic_uniform_plane_lag_plane_share_{frac}", s=0.5, rotation_ratio=rr, path_ratio=pr, plane_share=share, failed=failed))
    log("synthetic Q2 done")
    from scipy.spatial.transform import Rotation
    from dtp.chaining import pair_list
    for s in (0.9, 0.8, 0.7, 0.5, 0.0):
        num = np.zeros(2); den = np.zeros(2)
        for a, b in pair_list(len(T_ref), "keyframe", 5):
            if b != a + 5 or not np.isfinite(d0["ds"][a]):
                continue
            sh = np.flatnonzero(d0["valid"][a] & d0["valid"][b])
            X = d0["lifted"].X[a, sh].astype(float)
            Tab = relative_motion(T_ref, a, b)
            xi = np.r_[Rotation.from_matrix(Tab[:3, :3]).as_rotvec(), Tab[:3, 3]]
            xp = linearised_prediction(X, d0["on"][a, sh], X / X[:, 2:3], d0["normals"][a], xi, s)
            num += [np.linalg.norm(xp[:3]), np.linalg.norm(xp[3:])]; den += [np.linalg.norm(xi[:3]), np.linalg.norm(xi[3:])]
        rows.append(dict(experiment="linearised_uniform_plane_lag", s=s, rotation_ratio=num[0] / den[0], path_ratio=num[1] / den[1]))
    modes = [("real", 1.0), ("plane_homography", 1.0), ("all_predicted", 1.0),
             ("plane_scaled", 0.9), ("plane_scaled", 0.8), ("plane_scaled", 0.7), ("plane_scaled", 0.5)]
    for mode, s in modes:
        pts = real_pair_points(d0["data"], d0["lifted"], d0["valid"], d0["normals"], d0["ds"], d0["on"], mode, s)
        T_est, failed = chain_pairs(pts, len(T_ref), solver)
        rr, pr = motion_ratios(T_est, T_ref)
        r = dict(experiment=f"real_{mode}", s=s if mode == "plane_scaled" else np.nan, rotation_ratio=rr, path_ratio=pr, failed=failed)
        if mode in ("real", "plane_homography"):
            r.update({f"keyframe_{k}": v for k, v in yaw_tilt_split(T_est, T_ref, d0["normals"], d0["ds"]).items()})
            r.update({f"gap5_{k}": v for k, v in step_error_split(pts, T_ref, solver).items()})
        rows.append(r)
    write_csv(out / "q2_rotation_vs_translation.csv", rows)
    res["q2"] = rows
    log("Q2 done")

    # rotation-weighted lag (is the lag worse when the camera turns fast?)
    from scipy.stats import spearmanr as _sp
    lagp, rot = [], []
    for a in range(0, len(T_ref) - 5, 5):
        s = (m["a"] == a) & m["on"] & (m["fmag"] > MIN_FLOW)
        if s.sum() > 20:
            lagp.append(pooled_ratio(m["f_obs"][s], m["f_pred"][s]))
            rot.append(np.degrees(np.linalg.norm(Rotation.from_matrix(relative_motion(T_ref, a, a + 5)[:3, :3]).as_rotvec())))
    lagp, rot = np.array(lagp), np.array(rot)
    res["rotation_weighting"] = dict(spearman_lag_vs_rotation=float(_sp(lagp, rot)[0]),
                                     rotation_weighted_lag=float((lagp * rot).sum() / rot.sum()),
                                     median_pair_lag=float(np.median(lagp)))
    write_csv(out / "lag_vs_rotation_speed.csv", [res["rotation_weighting"]])

    if figures:
        make_figures(capture, base, runs, trackers, res, out)
        log("figures done")
    res["runtime_s"] = time.time() - t_start
    write_report(capture, res, out)
    log(f"wrote {out}")
    return res


# --------------------------------------------------------------------------- figures
TRACKER_COLORS = {"online": "#2a78d6", "offline": "#eb6834", "tapir": "#1baf7a", "locotrack": "#eda100"}
TRACKER_MARKERS = {"online": "o", "offline": "s", "tapir": "^", "locotrack": "D"}


def _pick_frame(m) -> int:
    """Frame with the most strongly lagging plane points (lag < 0.7, flow > 10 px)."""
    s = m["on"] & (m["fmag"] > 10) & (m["along"] < 0.7)
    return int(np.bincount(m["a"][s]).argmax())


def _table_mask(data, a, normals, ds, hw):
    """Pixels (at size hw) whose LiDAR depth lies on the frame's plane (6 mm)."""
    import cv2
    from dtp.geometry import backproject_depth, scale_K
    D = data.depth[a]
    X = backproject_depth(D, data.K_depth[a]).reshape(D.shape + (3,))
    mask = ((np.abs(X @ normals[a] - ds[a]) < PLANE_TOL) & (D > 0)).astype(np.uint8)
    return cv2.resize(mask, (hw[1], hw[0]), interpolation=cv2.INTER_NEAREST).astype(bool)


def make_figures(capture, base, runs, trackers, res, out: Path):
    import cv2
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    plt.rcParams.update({"font.size": 9, "axes.spines.top": False, "axes.spines.right": False,
                         "axes.edgecolor": "#52514e", "axes.labelcolor": "#0b0b0b", "grid.color": "#e4e3df"})
    d0 = runs[trackers[0]]
    m = d0["m"]
    T, K = base.T_wc_arkit, base.K_rgb

    # (a) + (c): lag map and highlight / shadow / structure masks for one frame
    a = _pick_frame(m)
    rgb = base.rgb[a]
    small = cv2.resize(rgb, (960, 720), interpolation=cv2.INTER_AREA)
    sel = (m["a"] == a) & (m["fmag"] > MIN_FLOW)
    fig, ax = plt.subplots(1, 3, figsize=(17, 5.0), constrained_layout=True)
    ax[0].imshow(small)
    off = sel & ~m["on"]
    ax[0].scatter(m["uv_a"][off, 0] / 2, m["uv_a"][off, 1] / 2, s=4, c="#8a8984", lw=0)
    pl = sel & m["on"]
    sc = ax[0].scatter(m["uv_a"][pl, 0] / 2, m["uv_a"][pl, 1] / 2, s=9, c=np.clip(m["along"][pl], 0.4, 1.2),
                       cmap="RdBu", vmin=0.4, vmax=1.6, lw=0)
    fig.colorbar(sc, ax=ax[0], shrink=0.8, label="tracked / predicted flow (plane points)")
    ax[0].set_title(f"(a) frame {a}: plane-point lag (gap 5); grey: off-plane", fontsize=9)
    hsv = cv2.cvtColor(cv2.resize(rgb, (640, 480), interpolation=cv2.INTER_AREA), cv2.COLOR_RGB2HSV).astype(np.float32) / 255
    sat = cv2.GaussianBlur(hsv[..., 1], (0, 0), 8); lum = cv2.GaussianBlur(hsv[..., 2], (0, 0), 8)
    tm = _table_mask(base, a, d0["normals"], d0["ds"], (480, 640))
    sheen = 1 - sat / np.percentile(sat[tm], 90)
    shade = lum / np.median(lum[tm])
    vis = np.full((480, 640, 3), 0.92)
    vis[tm] = 0.75
    vis[tm & (sheen > 0.15)] = (0.93, 0.63, 0.0)
    vis[tm & (shade < 0.85)] = (0.16, 0.47, 0.84)
    ax[1].imshow(vis)
    ax[1].set_title("(c) table: grey; sheen > 0.15: amber; shade < 0.85: blue", fontsize=9)
    maps = feature_maps(rgb)
    dist = maps["dist_struct"][0]
    im = ax[2].imshow(np.minimum(dist, 60), cmap="Greys_r")
    fig.colorbar(im, ax=ax[2], shrink=0.8, label="distance to strong structure (384x512 px)")
    s384 = 512 / 1920
    ax[2].scatter(m["uv_a"][pl, 0] * s384, m["uv_a"][pl, 1] * s384, s=7, c=np.clip(m["along"][pl], 0.4, 1.2),
                  cmap="RdBu", vmin=0.4, vmax=1.6, lw=0)
    ax[2].set_title("distance to strong structure (384x512) + plane-point lag", fontsize=9)
    for x in ax:
        x.set_xticks([]); x.set_yticks([])
    fig.savefig(out / "fig_lag_map.png", dpi=110)
    plt.close(fig)

    # (b): crops over 10 frames, tracked vs homography-predicted position
    uv = base.tracks.uv.astype(float)
    vis_ = d0["valid"]
    cand = np.flatnonzero(m["on"] & (m["along"] < 0.7) & (m["fmag"] > 15) & (m["fmag"] < 80)
                          & (m["F_dist_struct"] >= 20) & (m["a"] + 10 < len(T)))
    ctrl = np.flatnonzero(m["on"] & (np.abs(m["along"] - 1) < 0.05) & (m["fmag"] > 15) & (m["F_dist_struct"] < 3)
                          & (m["a"] + 10 < len(T)))
    picks = []
    for pool, nwant in ((cand, 3), (ctrl, 1)):
        rng = np.random.default_rng(1)
        for k in rng.permutation(pool):
            aa, pid = int(m["a"][k]), int(m["pid"][k])
            if not vis_[aa:aa + 11, pid].all() or any(abs(aa - p[0]) < 40 for p in picks):
                continue
            picks.append((aa, pid, pool is ctrl))
            if sum(p[2] == (pool is ctrl) for p in picks) == nwant:
                break
    steps = list(range(0, 11, 2))
    fig, ax = plt.subplots(len(picks), len(steps), figsize=(2.1 * len(steps), 2.25 * len(picks)), constrained_layout=True)
    ax = np.atleast_2d(ax)
    for r, (aa, pid, is_ctrl) in enumerate(picks):
        frames = base.rgb[np.arange(aa, aa + 11)]
        for c, dt in enumerate(steps):
            t = aa + dt
            H = plane_homography(K[aa], K[t], relative_motion(T, aa, t), d0["normals"][aa], d0["ds"][aa])
            ph = apply_h(H, uv[aa, pid][None])[0]
            pt = uv[t, pid]
            crop = cv2.getRectSubPix(frames[dt], (241, 241), (float(ph[0]), float(ph[1])))
            g = cv2.cvtColor(crop, cv2.COLOR_RGB2GRAY).astype(np.float32)
            if c == 0:
                lo, hi = np.percentile(g, [1, 99])      # one stretch per row (frame a)
            ax[r, c].imshow(np.clip((g - lo) / max(hi - lo, 1.0), 0, 1), cmap="gray", vmin=0, vmax=1)
            ax[r, c].plot(120, 120, "o", mfc="none", mec="#1baf7a", ms=10, mew=2)
            ax[r, c].plot(pt[0] - ph[0] + 120, pt[1] - ph[1] + 120, "+", c="#e34948", ms=12, mew=2)
            ax[r, c].set_xticks([]); ax[r, c].set_yticks([])
            if r == 0:
                ax[r, c].set_title(f"a + {dt}")
        ax[r, 0].set_ylabel(("control: near structure" if is_ctrl else "lagging") + f"\nframe {aa}, pt {pid}", fontsize=8)
    fig.suptitle("(b) 241x241 full-resolution grey crops, contrast stretched per row (1st-99th percentile of frame a)\n"
                 "centred on the surface position predicted by the plane homography (green circle); red + = tracked position",
                 fontsize=9)
    fig.savefig(out / "fig_lag_crops.png", dpi=100)
    plt.close(fig)

    # (d): lag vs texture and vs distance to structure, per tracker
    fig, ax = plt.subplots(1, 2, figsize=(12, 4.2), constrained_layout=True)
    for trk in trackers:
        for grp, ls in (("table", "-"), ("off_plane", "--")):
            rows = [r for r in res["texture"] if r["tracker"] == trk and r["group"] == grp and np.isfinite(r["median"])]
            x = [r["st_median"] for r in rows]
            ax[0].plot(x, [r["median"] for r in rows], ls, color=TRACKER_COLORS[trk], marker=TRACKER_MARKERS[trk], ms=5, lw=2,
                       label=f"{trk}, {grp.replace('_', '-')}")
            ax[0].fill_between(x, [r["ci_lo"] for r in rows], [r["ci_hi"] for r in rows], color=TRACKER_COLORS[trk], alpha=0.12, lw=0)
    ax[0].set_xscale("log"); ax[0].axhline(1, color="#8a8984", lw=1)
    ax[0].set_xlabel("Shi-Tomasi score at the tracked pixel, 384x512 (octile medians)")
    ax[0].set_ylabel("median tracked / predicted flow (gap 5), 95 % CI")
    ax[0].legend(fontsize=7, ncol=2, frameon=False); ax[0].grid(True, lw=0.5)
    ax[0].set_title("(d) lag vs texture at the point")
    centers = [1, 3.5, 7.5, 15, 30, 60]
    for trk in trackers:
        for grp, ls in (("table", "-"), ("background", ":")):
            rows = [r for r in res["structure"] if r["tracker"] == trk and r["group"] == grp]
            y = [r["median"] for r in rows]
            ax[1].plot(centers, y, ls, color=TRACKER_COLORS[trk], marker=TRACKER_MARKERS[trk], ms=5, lw=2, label=f"{trk}, {grp}")
            ax[1].fill_between(centers, [r["ci_lo"] for r in rows], [r["ci_hi"] for r in rows], color=TRACKER_COLORS[trk], alpha=0.12, lw=0)
    ax[1].set_xscale("log"); ax[1].axhline(1, color="#8a8984", lw=1)
    ax[1].set_xticks(centers); ax[1].set_xticklabels(["0-2", "2-5", "5-10", "10-20", "20-40", "40+"])
    ax[1].set_xlabel("distance to nearest strong structure (384x512 px)")
    ax[1].legend(fontsize=7, ncol=2, frameon=False); ax[1].grid(True, lw=0.5)
    ax[1].set_title("lag vs distance to strong image structure")
    fig.savefig(out / "fig_lag_vs_texture.png", dpi=110)
    plt.close(fig)

    # Q2 figure
    q = res["q2"]
    fig, ax = plt.subplots(1, 2, figsize=(11, 4), constrained_layout=True, sharey=True)
    for j, (key, title) in enumerate((("rotation_ratio", "rotation over 1 s / ARKit"), ("path_ratio", "path over 1 s / ARKit"))):
        syn = [r for r in q if r["experiment"] == "synthetic_uniform_plane_lag"]
        lin = [r for r in q if r["experiment"] == "linearised_uniform_plane_lag"]
        sc_ = [r for r in q if r["experiment"] == "real_plane_scaled"]
        ax[j].plot([r["s"] for r in syn], [r[key] for r in syn], "-o", color="#2a78d6", lw=2, ms=5, label="synthetic: uniform plane lag s")
        ax[j].plot([r["s"] for r in lin], [r[key] for r in lin], "--", color="#2a78d6", lw=1.5, label="linearised prediction (|omega|, |t| per step)")
        ax[j].plot([r["s"] for r in sc_], [r[key] for r in sc_], "-s", color="#eb6834", lw=2, ms=5, label="real tracks, plane displacement x s")
        for name, mk, lab in (("real_real", "*", "real tracks (default)"), ("real_plane_homography", "D", "real, plane points homography-consistent")):
            r = [x for x in q if x["experiment"] == name][0]
            ax[j].plot([1.0], [r[key]], mk, color="#0b0b0b" if name == "real_real" else "#1baf7a", ms=11, label=lab, ls="none")
        ax[j].axhline(1, color="#8a8984", lw=1); ax[j].set_xlabel("s (plane points' image motion factor)")
        ax[j].set_title(title); ax[j].grid(True, lw=0.5)
    ax[0].set_ylabel("ratio estimate / ARKit")
    ax[1].legend(fontsize=7, frameon=False, loc="lower right")
    fig.savefig(out / "fig_q2.png", dpi=110)
    plt.close(fig)


# --------------------------------------------------------------------------- report
def _md_table(rows, cols, fmt=".3f"):
    if not rows:
        return "(none)\n"
    out = "| " + " | ".join(cols) + " |\n|" + "---|" * len(cols) + "\n"
    for r in rows:
        cells = []
        for c in cols:
            v = r.get(c, "")
            cells.append(f"{v:{fmt}}" if isinstance(v, (float, np.floating)) and np.isfinite(v) else ("" if isinstance(v, float) else str(v)))
        out += "| " + " | ".join(cells) + " |\n"
    return out


def write_report(capture, res, out: Path):
    L = [f"# Plane-lag analysis: {capture}", "",
         "Written by `scripts/analyze_plane_lag.py`; interpretation in `notes/plane_lag.md`. "
         "Lag = tracked flow / predicted flow over 5 frames (plane points: plane homography from ARKit; "
         "other points: LiDAR + ARKit). Medians with 95 % cluster-bootstrap intervals (resampling tracks).", "",
         "## Lag by surface group", "",
         _md_table(res["groups"], ["tracker", "group", "n", "median", "ci_lo", "ci_hi", "pooled_ratio", "median_abs_across",
                                   "median_lag_lidar_prediction", "median_px_homography_vs_lidar", "alpha_rot", "beta_trans",
                                   "alpha_rot_far", "beta_trans_far"]),
         "## Lag vs distance to strong structure (384x512 px)", "",
         _md_table([r for r in res["structure"] if r["group"] in ("table", "background")],
                   ["tracker", "group", "dist_lo", "dist_hi", "n", "median", "ci_lo", "ci_hi"]),
         "## Equal low texture, far from structure (table texture quintiles)", "",
         _md_table(res["matched"], ["tracker", "table_texture_quintile", "group", "n", "median", "ci_lo", "ci_hi"]),
         "## Spatial correlation of the texture-controlled residual lag", "",
         _md_table(res["spatial"], list(res["spatial"][0].keys())),
         "## Appearance asymmetry along the predicted flow (online tracks)", "",
         _md_table(res["appearance"], list(res["appearance"][0].keys()) if res["appearance"] else []),
         "## Sheen / shade (online, plane points)", "",
         _md_table(res["sheen"], ["kind", "lo", "hi", "texture", "n", "median", "ci_lo", "ci_hi"]),
         "## Query category and track age (online, plane points)", "",
         _md_table(res["age"], list(res["age"][1].keys())),
         _md_table(res["age"][:1], list(res["age"][0].keys())),
         "## Gap and flow magnitude (online)", "",
         _md_table(res["flow"], ["kind", "gap", "flow_lo", "flow_hi", "n", "median", "pooled"]),
         "## Lag vs rotation speed (online, plane points, per 5-frame step)", "",
         _md_table([res["rotation_weighting"]], list(res["rotation_weighting"].keys())),
         "## Q2: rotation vs translation", "",
         _md_table(res["q2"], ["experiment", "s", "rotation_ratio", "path_ratio", "failed", "keyframe_yaw", "keyframe_tilt",
                               "keyframe_step_inplane", "keyframe_step_normal", "gap5_rotation_ratio", "gap5_step_ratio",
                               "gap5_centroid_term_along", "gap5_rotation_lever_term_along", "gap5_centroid_term_abs",
                               "gap5_rotation_lever_term_abs"]),
         "Figures: `fig_lag_map.png`, `fig_lag_crops.png`, `fig_lag_vs_texture.png`, `fig_q2.png`.", "",
         f"Runtime: {res.get('runtime_s', float('nan')):.0f} s.", ""]
    (out / "plane_lag.md").write_text("\n".join(L))


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("captures", nargs="+")
    ap.add_argument("--segment", default="full")
    ap.add_argument("--trackers", default="online,offline,tapir,locotrack")
    ap.add_argument("--no-figures", action="store_true")
    args = ap.parse_args(argv)
    for cap in args.captures:
        analyze(cap, args.segment, tuple(args.trackers.split(",")), figures=not args.no_figures)


if __name__ == "__main__":
    main()
