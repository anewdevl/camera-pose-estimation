"""Failure-diagnosis measures on synthetic scenes with known poses, tracks and depth."""
from __future__ import annotations

import importlib.util
from pathlib import Path

import numpy as np
import pytest

from dtp import diagnose as dg
from dtp import io
from dtp.geometry import lift_tracks, project
from dtp.tracks import Tracks
from helpers import smooth_trajectory, world_to_camera

K = np.array([[200.0, 0.0, 127.5], [0.0, 200.0, 95.5], [0.0, 0.0, 1.0]])
HW = (192, 256)


def wall_depth(T_wc: np.ndarray, distance: float = 3.0, tilt: float = 0.2) -> np.ndarray:
    """Exact depth map of the plane ``z + tilt * x = distance`` (world) seen from pose T_wc."""
    h, w = HW
    v, u = np.mgrid[0:h, 0:w]
    rays = np.stack([(u - K[0, 2]) / K[0, 0], (v - K[1, 2]) / K[1, 1], np.ones((h, w))], axis=-1)
    normal = np.array([tilt, 0.0, 1.0])
    rays_w = rays @ T_wc[:3, :3].T
    return ((distance - normal @ T_wc[:3, 3]) / (rays_w @ normal)).astype(np.float32)


def scene(n_frames: int = 6, n_points: int = 300, seed: int = 0):
    """A camera moving past random static points: poses, exact tracks and exact 3D points."""
    rng = np.random.default_rng(seed)
    T_wc = smooth_trajectory(n_frames, turn_deg=8.0, length=0.5)
    X_w = np.stack([rng.uniform(-1.0, 1.5, n_points), rng.uniform(-0.8, 0.8, n_points),
                    rng.uniform(2.0, 4.0, n_points)], axis=1)
    uv = np.zeros((n_frames, n_points, 2), np.float32)
    X_cam = np.zeros((n_frames, n_points, 3))
    for i in range(n_frames):
        X_cam[i] = world_to_camera(T_wc[i], X_w)
        uv[i] = project(X_cam[i], K)[0]
    tracks = Tracks(uv=uv, vis=np.ones((n_frames, n_points), bool),
                    conf=np.ones((n_frames, n_points), np.float32),
                    query_frame=np.zeros(n_points, np.int64))
    return T_wc, tracks, X_cam, np.repeat(K[None], n_frames, axis=0)


# ------------------------------------------------------------------ tracks, no depth
def test_sampson_error_is_zero_for_perfect_tracks():
    T_wc, tracks, _, Ks = scene()
    errors, points = dg.epipolar_errors(tracks, T_wc, Ks, 0, 5)
    assert len(points) == tracks.n_points
    assert errors.max() < 1e-3   # tracks are stored as float32 pixels


def test_sampson_error_grows_with_track_noise():
    T_wc, tracks, _, Ks = scene()
    rng = np.random.default_rng(1)
    medians = []
    for sigma in (0.5, 2.0, 8.0):
        noisy = Tracks(uv=tracks.uv + rng.normal(0.0, sigma, tracks.uv.shape), vis=tracks.vis,
                       conf=tracks.conf, query_frame=tracks.query_frame)
        medians.append(dg.summarise_px(dg.epipolar_errors(noisy, T_wc, Ks, 0, 5)[0])["median"])
    assert medians[0] < medians[1] < medians[2]
    assert 0.2 < medians[0] < 1.0 and 3.0 < medians[2] < 16.0   # same order as the injected noise


def test_sampson_error_ignores_reference_scale_and_skips_tiny_baselines():
    T_wc, tracks, _, Ks = scene()
    scaled = T_wc.copy()
    scaled[:, :3, 3] *= 7.0
    assert dg.epipolar_errors(tracks, scaled, Ks, 0, 5)[0].max() < 1e-3
    still = np.repeat(np.eye(4)[None], tracks.n_frames, axis=0)
    errors, points = dg.epipolar_errors(tracks, still, Ks, 0, 5)
    assert len(errors) == 0 and len(points) == 0


def test_epipolar_errors_use_only_points_visible_in_both_frames():
    T_wc, tracks, _, Ks = scene()
    tracks.vis[5, :100] = False
    mask = np.ones_like(tracks.vis)
    mask[0, 100:150] = False
    _, points = dg.epipolar_errors(tracks, T_wc, Ks, 0, 5, mask=mask)
    assert points.min() == 150 and len(points) == tracks.n_points - 150


def test_summaries_and_age_split():
    errors = np.array([0.5, 1.0, 2.0, 20.0, np.nan])
    s = dg.summarise_px(errors)
    assert s["n"] == 4 and s["median"] == pytest.approx(1.5) and s["gross_frac"] == pytest.approx(0.25)
    assert dg.summarise_px(np.zeros(0))["median"] is None
    by_age = dg.split_by_age(errors[:4], np.array([0, 29, 30, 500]))
    assert list(by_age) == dg.age_bin_labels() == ["0-29", "30-89", "90-179", "180+"]
    assert [by_age[k]["n"] for k in by_age] == [2, 1, 0, 1]


def test_track_survival_counts():
    _, tracks, _, _ = scene(n_frames=6, n_points=10)
    tracks.query_frame[5:] = 3
    tracks.vis[4:, 0] = False
    tracks.vis[:, 9] = False
    usable = tracks.vis.copy()
    usable[:, 1] = False
    s = dg.track_survival(tracks, usable & (np.arange(6)[:, None] >= tracks.query_frame))
    assert s["started"].tolist() == [5, 5, 5, 10, 10, 10]
    assert s["visible"].tolist() == [5, 5, 5, 9, 8, 8]
    assert len(s["visible_length"]) == 9 and s["visible_length"][0] == 4
    assert s["usable_length"][1] == 0


# ------------------------------------------------------------------ depth, no tracks
def test_depth_warp_error_is_zero_for_perfect_depth():
    T_wc = smooth_trajectory(4, turn_deg=6.0, length=0.3)
    T_ab = dg.relative_pose(T_wc, 0, 3)
    out = dg.warp_depth_error(wall_depth(T_wc[0]), K, wall_depth(T_wc[3]), K, T_ab)
    assert out["n"] > 0.5 * HW[0] * HW[1]
    assert out["abs_median"] < 1e-3 and out["rel_median"] < 1e-3 and out["outlier_frac"] == 0.0


def test_depth_warp_error_grows_with_depth_bias():
    T_wc = smooth_trajectory(4, turn_deg=6.0, length=0.3)
    T_ab = dg.relative_pose(T_wc, 0, 3)
    Da, Db = wall_depth(T_wc[0]), wall_depth(T_wc[3])
    results = [dg.warp_depth_error(Da * (1.0 + bias), K, Db, K, T_ab) for bias in (0.01, 0.03, 0.10)]
    medians = [r["rel_median"] for r in results]
    assert medians[0] < medians[1] < medians[2]
    assert medians[0] == pytest.approx(0.01, abs=0.004) and medians[2] == pytest.approx(0.10, abs=0.02)
    assert all(r["signed_median"] > 0 for r in results)         # the warped depth is too large
    assert results[0]["outlier_frac"] < 0.05 < 0.95 < results[2]["outlier_frac"]


def test_depth_warp_error_sees_a_wrong_reference_pose():
    T_wc = smooth_trajectory(4, turn_deg=6.0, length=0.3)
    wrong = dg.relative_pose(T_wc, 0, 3)
    wrong[2, 3] += 0.05    # 5 cm error along the optical axis looks like a 5 cm depth error
    out = dg.warp_depth_error(wall_depth(T_wc[0]), K, wall_depth(T_wc[3]), K, wrong)
    assert out["abs_median"] == pytest.approx(0.05, abs=0.01)


def test_depth_warp_handles_invalid_pixels_and_masks():
    T_wc = smooth_trajectory(4, turn_deg=6.0, length=0.3)
    T_ab = dg.relative_pose(T_wc, 0, 3)
    Da, Db = wall_depth(T_wc[0]), wall_depth(T_wc[3])
    assert dg.warp_depth_error(np.zeros_like(Da), K, Db, K, T_ab)["n"] == 0
    assert dg.warp_depth_error(Da, K, np.zeros_like(Db), K, T_ab)["abs_median"] is None
    half = np.zeros(HW, bool)
    half[:, :128] = True
    full, masked = (dg.warp_depth_error(Da, K, Db, K, T_ab, mask_a=m) for m in (None, half))
    assert 0 < masked["n"] < full["n"]


def test_translation_scale_from_depth_finds_a_mis_scaled_reference():
    T_wc = smooth_trajectory(4, turn_deg=6.0, length=0.6)
    Da, Db = wall_depth(T_wc[0]), wall_depth(T_wc[3])
    scales = np.arange(0.8, 1.21, 0.04)
    T_ab = dg.relative_pose(T_wc, 0, 3)
    best, curve = dg.translation_scale_from_depth(Da, K, Db, K, T_ab, scales)
    assert best == pytest.approx(1.0, abs=0.02) and len(curve) == len(scales)
    long = T_ab.copy()
    long[:3, 3] *= 1.1                           # a reference that reports 10 % too much translation
    best, _ = dg.translation_scale_from_depth(Da, K, Db, K, long, scales)
    assert best == pytest.approx(1 / 1.1, abs=0.02)
    assert dg.translation_scale_from_depth(Da, K, Db, K, long, np.array([1.0, 1.1, 1.2]))[0] is None
    assert dg.translation_scale_from_depth(np.zeros_like(Da), K, Db, K, T_ab, scales)[0] is None


def test_depth_agreement_between_two_resolutions():
    T_wc = smooth_trajectory(2)
    D1 = wall_depth(T_wc[0])
    D2 = np.repeat(np.repeat(D1, 2, axis=0), 2, axis=1)      # the same map at twice the resolution
    K2 = K.copy()
    K2[:2] = K[:2] * 2.0
    K2[:2, 2] = (K[:2, 2] + 0.5) * 2.0 - 0.5
    same = dg.depth_agreement(D1, K, D2, K2)
    assert same["n"] > 0.9 * D1.size and same["rel_median"] < 2e-3
    biased = dg.depth_agreement(D1, K, D2 * 1.05, K2)
    assert biased["rel_median"] == pytest.approx(0.05, abs=0.005) and biased["signed_median"] > 0
    assert dg.depth_agreement(np.zeros_like(D1), K, D2, K2)["n"] == 0


def test_confidence_fractions():
    conf = np.zeros((2, 4, 5), np.uint8)
    conf[0, :2] = 2
    conf[1] = 1
    assert np.allclose(dg.confidence_fractions(conf), [[0.5, 0.0, 0.5], [0.0, 1.0, 0.0]])


# ------------------------------------------------------------------ both together
def test_residual_split_separates_depth_and_track_errors():
    T_wc, _, X_cam, _ = scene()
    T_ab = dg.relative_pose(T_wc, 0, 5)
    along, lateral = dg.residual_split(X_cam[0], X_cam[5], T_ab)
    assert np.abs(along).max() < 1e-9 and lateral.max() < 1e-9
    deeper = X_cam[0] * 1.02                     # depth error in frame a: along the ray
    along, lateral = dg.residual_split(deeper, X_cam[5], T_ab)
    assert np.median(np.abs(along)) > 5 * np.median(lateral)
    shifted = X_cam[0] + [0.03, 0.0, 0.0]        # sideways error: mostly lateral
    along, lateral = dg.residual_split(shifted, X_cam[5], T_ab)
    assert np.median(lateral) > 2 * np.median(np.abs(along))


def test_pose_error_and_motion_magnitude():
    T_wc = smooth_trajectory(5)
    T_ab = dg.relative_pose(T_wc, 0, 4)
    assert dg.pose_error(T_ab, T_ab) == pytest.approx((0.0, 0.0), abs=1e-6)
    longer = T_ab.copy()
    longer[:3, 3] *= 2.0
    assert dg.pose_error(longer, T_ab, scale=2.0)[0] == pytest.approx(0.0, abs=1e-12)
    trans, rot = dg.motion_magnitude(T_ab)
    assert trans == pytest.approx(np.linalg.norm(T_ab[:3, 3])) and rot == pytest.approx(20.0, abs=1e-6)


# ------------------------------------------------------------------ swap helpers
def test_reference_projected_tracks_reproduce_exact_tracks():
    T_wc, tracks, X_cam, Ks = scene()
    noisy = Tracks(uv=tracks.uv + np.random.default_rng(2).normal(0, 3.0, tracks.uv.shape),
                   vis=tracks.vis, conf=tracks.conf, query_frame=tracks.query_frame)
    noisy.uv[0] = tracks.uv[0]                   # the query pixel itself is where the anchor is read
    swapped, anchor = dg.reference_projected_tracks(noisy, X_cam, np.ones_like(tracks.vis), T_wc, Ks)
    assert np.all(anchor == 0)
    assert np.abs(swapped.uv - tracks.uv).max() < 1e-2
    assert swapped.vis is not noisy.vis and np.array_equal(swapped.vis, noisy.vis)
    assert swapped.meta["swap"] == "reference_projected"


def test_reference_projected_tracks_anchor_rules():
    T_wc, tracks, X_cam, Ks = scene(n_points=20)
    ok = np.ones_like(tracks.vis)
    ok[:2, 0] = False            # point 0: first usable frame is 2
    ok[:, 1] = False             # point 1: never usable
    X = X_cam.copy()
    X[0, 2] = np.nan             # point 2: no 3D point in frame 0
    swapped, anchor = dg.reference_projected_tracks(tracks, X, ok, T_wc, Ks)
    assert anchor[0] == 2 and anchor[1] == -1 and anchor[2] == 1 and np.all(anchor[3:] == 0)
    assert np.isnan(swapped.uv[:, 1]).all()
    assert np.abs(swapped.uv[:, 0] - tracks.uv[:, 0]).max() < 1e-2


def test_swapped_tracks_give_the_reference_motion_through_the_pipeline_pieces():
    """Exact depth + reference-projected tracks -> lifted points consistent with the reference."""
    T_wc = smooth_trajectory(4, turn_deg=6.0, length=0.3)
    depth = np.stack([wall_depth(T) for T in T_wc])
    Ks = np.repeat(K[None], 4, axis=0)
    rng = np.random.default_rng(3)
    uv0 = np.stack([rng.uniform(40, 215, 80), rng.uniform(30, 160, 80)], axis=1)
    uv = np.repeat(uv0[None], 4, axis=0) + rng.normal(0, 4.0, (4, 80, 2))   # useless tracks
    uv[0] = uv0
    bad = Tracks(uv=uv, vis=np.ones((4, 80), bool), conf=np.ones((4, 80), np.float32),
                 query_frame=np.zeros(80, np.int64))
    lifted = lift_tracks(bad, depth, Ks, Ks)
    swapped, _ = dg.reference_projected_tracks(bad, lifted.X, lifted.has_depth, T_wc, Ks)
    relifted = lift_tracks(swapped, depth, Ks, Ks)
    T_ab = dg.relative_pose(T_wc, 0, 3)
    both = relifted.has_depth[0] & relifted.has_depth[3]
    along, lateral = dg.residual_split(relifted.X[0, both], relifted.X[3, both], T_ab)
    assert both.sum() > 60
    assert np.median(np.abs(along)) < 2e-3 and np.median(lateral) < 2e-3


def _wall_scene(n: int = 11, n_points: int = 120, noise_px: float = 4.0):
    """Exact depth maps of a tilted wall, with tracks that are exact only in frame 0."""
    T_wc = smooth_trajectory(n, turn_deg=10.0, length=0.6)
    depth = np.stack([wall_depth(T) for T in T_wc])
    Ks = np.repeat(K[None], n, axis=0)
    rng = np.random.default_rng(4)
    uv0 = np.stack([rng.uniform(60, 200, n_points), rng.uniform(30, 160, n_points)], axis=1)
    X0 = lift_tracks(Tracks(uv=uv0[None], vis=np.ones((1, n_points), bool),
                            conf=np.ones((1, n_points), np.float32),
                            query_frame=np.zeros(n_points, np.int64)), depth[:1], Ks[:1], Ks[:1]).X[0]
    X_w = X0 @ T_wc[0, :3, :3].T + T_wc[0, :3, 3]
    uv = np.stack([project(world_to_camera(T, X_w), K)[0] for T in T_wc])
    uv[1:] += rng.normal(0, noise_px, uv[1:].shape)
    tracks = Tracks(uv=uv, vis=np.ones((n, n_points), bool), conf=np.ones((n, n_points), np.float32),
                    query_frame=np.zeros(n_points, np.int64))
    return T_wc, depth, Ks, tracks


def test_pair_swap_chain_recovers_the_reference_with_exact_depth():
    from dtp import filters
    from dtp.chaining import chain
    from dtp.pipeline import load_config

    T_wc, depth, Ks, tracks = _wall_scene()
    cfg = load_config({"filters": dict(filters.NO_FILTERS), "solver": {"method": "kabsch"}})
    lifted = lift_tracks(tracks, depth, Ks, Ks)
    valid = filters.combine(tracks, lifted, cfg["filters"])
    noisy, _ = chain(lifted.X, valid, solver=cfg["solver"])
    swapped, info = dg.pair_swap_chain(tracks, lifted.X, valid, depth, Ks, Ks, None, None, T_wc, cfg)
    reference = np.linalg.inv(T_wc[0]) @ T_wc

    def end_error(T):
        return np.linalg.norm(T[-1, :3, 3] - reference[-1, :3, 3])

    assert info["n_failed_pairs"] == 0 and len(info["pairs"]) == len(T_wc) - 1
    assert [(r["a"], r["b"]) for r in info["pairs"]][:6] == [(0, 1), (0, 2), (0, 3), (0, 4), (0, 5), (5, 6)]
    # the second pixel is exact, but the 4-px noise of the tracker's pixel in the first frame
    # of each later pair remains; the swap must still be far better than the noisy tracks
    assert end_error(swapped) < 0.5 * end_error(noisy)
    exact = Tracks(uv=tracks.uv.copy(), vis=tracks.vis, conf=tracks.conf, query_frame=tracks.query_frame)
    exact.uv[5] = project(lifted.X[0] @ dg.relative_pose(T_wc, 0, 5)[:3, :3].T
                          + dg.relative_pose(T_wc, 0, 5)[:3, 3], K)[0]
    lifted_exact = lift_tracks(exact, depth, Ks, Ks)
    clean, _ = dg.pair_swap_chain(exact, lifted_exact.X, valid, depth, Ks, Ks, None, None, T_wc, cfg)
    assert end_error(clean) < 2e-3


def test_motion_ratio():
    T_ref = smooth_trajectory(61, turn_deg=40.0, length=2.0)
    assert dg.motion_ratio(T_ref, T_ref, 10) == pytest.approx((1.0, 1.0))
    short = T_ref.copy()
    short[:, :3, 3] *= 0.9                       # same rotations, 10 % less translation
    trans, rot = dg.motion_ratio(short, T_ref, 10)
    assert trans == pytest.approx(0.9, abs=1e-6) and rot == pytest.approx(1.0)
    assert dg.motion_ratio(T_ref[:5], T_ref[:5], 10) == (None, None)


def test_spearman():
    x = np.arange(10.0)
    assert dg.spearman(x, x ** 3) == pytest.approx(1.0)
    assert dg.spearman(x, -x) == pytest.approx(-1.0)
    assert dg.spearman(x, np.ones(10)) is None
    assert dg.spearman(np.array([1.0, np.nan]), np.array([1.0, 2.0])) is None


# ------------------------------------------------------------------ the evaluation script
def _load_script(name: str):
    path = io.REPO_ROOT / "scripts" / f"{name}.py"
    spec = importlib.util.spec_from_file_location(f"dtp_script_{name}", path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def test_evaluation_works_with_arkit_only(tmp_path: Path):
    """A capture without any pseudo-GT still gets its metrics rows, table and figures."""
    ev = _load_script("evaluate")
    T_ref = smooth_trajectory(60, turn_deg=30.0, length=1.5)
    frames = np.arange(100, 160)
    est = T_ref.copy()
    est[:, :3, 3] += np.random.default_rng(0).normal(0, 0.01, (60, 3))
    references = {"arkit": io.Reference("arkit", T_ref, frames, True, "arkit")}
    rows = ev.estimate_rows("seg", est, frames, references, fps=30.0)
    assert [(r["reference"], r["alignment"]) for r in rows] == [("arkit", "se3"), ("arkit", "sim3")]
    assert all(0.5 < r["ate_cm"] < 3.0 for r in rows)
    assert ev.cross_reference_rows("seg", references, fps=30.0) == []
    assert ev.headline_reference(references) == "arkit"
    ev.plot_overlay(tmp_path / "overlay.png", "seg", est, frames, references)
    ev.plot_error_over_time(tmp_path / "error.png", "seg", est, frames, references)
    assert (tmp_path / "overlay.png").stat().st_size > 0 and (tmp_path / "error.png").stat().st_size > 0


def test_cross_reference_table_is_in_metres_of_the_metric_reference():
    """A reference that is the same path at another scale agrees perfectly once aligned."""
    ev = _load_script("evaluate")
    T_ref = smooth_trajectory(60, turn_deg=30.0, length=1.5)
    frames = np.arange(60)
    small = T_ref[::10].copy()
    small[:, :3, 3] *= 0.1                       # a non-metric model: same shape, arbitrary scale
    bent = small.copy()
    bent[:, :3, 3] += np.random.default_rng(0).normal(0, 0.002, (6, 3))   # 2 mm there = 2 cm here
    references = {"model_a": io.Reference("model_a", small, frames[::10], False, "pseudo_gt"),
                  "model_b": io.Reference("model_b", bent, frames[::10], False, "pseudo_gt"),
                  "arkit": io.Reference("arkit", T_ref, frames, True, "arkit")}
    rows = {(r["a"], r["b"]): r for r in ev.cross_reference_rows("seg", references, fps=30.0)}
    assert set(rows) == {("model_a", "model_b"), ("model_a", "arkit"), ("model_b", "arkit")}
    assert rows[("model_a", "arkit")]["ate_cm"] < 1e-6
    assert 1.0 < rows[("model_b", "arkit")]["ate_cm"] < 5.0
    assert 1.0 < rows[("model_a", "model_b")]["ate_cm"] < 5.0      # not 0.1-0.5: metres, not model units
    assert ev.headline_reference(references) == "model_a"          # no pi3x_k: first pseudo-GT
