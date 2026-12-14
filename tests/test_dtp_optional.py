"""Optional items on synthetic data: depth-scale alignment, ICP refinement and its guard,
swapping in another tracker's tracks, and the variant handling of ``exp_depth.py`` /
``exp_trackers.py``."""
import dataclasses
import importlib.util
import sys
from pathlib import Path

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from dtp import depth_sources, icp, pipeline, trackers
from dtp.geometry import scale_K
from dtp.tracks import Tracks, load_tracks, save_tracks
from helpers import smooth_trajectory, world_to_camera

SCRIPTS = Path(__file__).resolve().parents[1] / "scripts"
sys.path.insert(0, str(SCRIPTS))                  # the scripts import ``optional_common`` by name


def load_script(name: str):
    spec = importlib.util.spec_from_file_location(name, SCRIPTS / f"{name}.py")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


exp_depth, exp_trackers = load_script("exp_depth"), load_script("exp_trackers")

H, W = 192, 256                                   # the resolution of iPhone LiDAR depth maps
K = np.array([[210.0, 0, 127.5], [0, 210.0, 95.5], [0, 0, 1]])
# a room corner: three walls n . X = d in the world frame, so every motion is constrained
CORNER = [(np.array([0.0, 0.0, 1.0]), 3.0), (np.array([1.0, 0.0, 0.0]), 1.2),
          (np.array([0.0, 1.0, 0.0]), 1.0)]
WALL = CORNER[:1]


def render(T_wc: np.ndarray, planes=CORNER, K=K, hw=(H, W)) -> np.ndarray:
    """z-depth of the nearest plane along every pixel's ray."""
    v, u = np.mgrid[0:hw[0], 0:hw[1]]
    rays = np.stack([u, v, np.ones_like(u)], -1).reshape(-1, 3) @ np.linalg.inv(K).T
    rays_w = rays @ T_wc[:3, :3].T
    depth = np.full(len(rays), np.inf)
    for normal, d in planes:
        t = (d - normal @ T_wc[:3, 3]) / (rays_w @ normal)
        depth = np.minimum(depth, np.where(t > 0, t, np.inf))
    return depth.reshape(hw).astype(np.float32)


def pose(rotvec_deg, translation) -> np.ndarray:
    T = np.eye(4)
    T[:3, :3] = Rotation.from_rotvec(np.deg2rad(rotvec_deg)).as_matrix()
    T[:3, 3] = translation
    return T


# ------------------------------------------------------------------ depth sources
def _two_sources(n=4, scale=0.8, flicker=0.0):
    """LiDAR-like depth and a higher-resolution 'model' depth that is ``1/scale`` too large."""
    T = smooth_trajectory(n, turn_deg=4.0, length=0.2)
    K_model, hw_model = scale_K(K, 2), (2 * H, 2 * W)
    lidar = np.stack([render(t) for t in T])
    true_scale = scale * (1 + flicker * np.linspace(-1, 1, n))
    model = np.stack([render(t, K=K_model, hw=hw_model) / s for t, s in zip(T, true_scale)])
    Ks = np.repeat(K[None], n, 0)
    return model, np.repeat(K_model[None], n, 0), lidar, Ks, true_scale


def test_clip_scale_alignment_recovers_a_known_scale():
    model, K_model, lidar, K_lidar, true_scale = _two_sources(scale=0.8)
    aligned, info = depth_sources.align_to_lidar(model, K_model, lidar, K_lidar, mode="clip")
    assert info["clip_scale"] == pytest.approx(0.8, rel=2e-3)
    assert info["uses_lidar"] and info["n_fallback_frames"] == 0
    accuracy = depth_sources.accuracy_vs_lidar(aligned, K_model, lidar, K_lidar)
    assert accuracy["ratio"] == pytest.approx(1.0, abs=2e-3) and accuracy["delta_105"] > 0.99
    raw = depth_sources.accuracy_vs_lidar(model, K_model, lidar, K_lidar)
    assert raw["ratio"] == pytest.approx(1.25, rel=2e-3) and raw["delta_105"] < 0.01
    assert raw["bias_cm"] > 0 and raw["abs_rel"] == pytest.approx(0.25, abs=0.01)


def test_frame_scale_follows_a_scale_that_changes_over_time():
    model, K_model, lidar, K_lidar, true_scale = _two_sources(scale=0.8, flicker=0.1)
    _, clip = depth_sources.align_to_lidar(model, K_model, lidar, K_lidar, mode="clip")
    _, frame = depth_sources.align_to_lidar(model, K_model, lidar, K_lidar, mode="frame")
    assert np.allclose(frame["scale"], true_scale, rtol=3e-3)
    assert np.ptp(clip["scale"]) == 0 and np.all(frame["shift"] == 0)


def test_scale_and_shift_fit_is_robust_to_outliers():
    rng = np.random.default_rng(0)
    pred = rng.uniform(0.5, 4.0, 5000)
    lidar = 0.7 * pred + 0.15 + rng.normal(0, 0.002, 5000)
    lidar[:500] += rng.uniform(0.5, 2.0, 500)                 # 10 % gross disagreements
    s, t = depth_sources.fit_scale_shift(pred, lidar)
    assert s == pytest.approx(0.7, abs=5e-3) and t == pytest.approx(0.15, abs=1e-2)
    model, K_model, lidar_maps, K_lidar, _ = _two_sources(scale=1.0)
    aligned, info = depth_sources.align_to_lidar((model - 0.2) / 0.9, K_model, lidar_maps, K_lidar,
                                                 mode="frame_affine")
    assert np.allclose(info["scale"], 0.9, atol=5e-3) and np.allclose(info["shift"], 0.2, atol=1e-2)


def test_alignment_uses_only_confident_lidar_pixels_and_keeps_holes():
    model, K_model, lidar, K_lidar, _ = _two_sources(scale=0.8)
    conf = np.full(lidar.shape, 2, np.uint8)
    conf[:, :, : W // 2] = 0
    lidar = lidar.copy()
    lidar[:, :, : W // 2] *= 3.0                               # garbage where confidence is low
    model = model.copy()
    model[:, :10] = 0                                          # a hole in the model depth
    aligned, info = depth_sources.align_to_lidar(model, K_model, lidar, K_lidar, conf, mode="frame")
    assert np.allclose(info["scale"], 0.8, rtol=3e-3)
    assert np.all(aligned[:, :10] == 0)
    with pytest.raises(ValueError):
        depth_sources.align_to_lidar(model, K_model, lidar, K_lidar, mode="median")


def test_model_depth_folder_round_trip(tmp_path):
    from dtp import io
    depth = np.stack([render(pose([0, 0, 0], [0, 0, 0])), render(pose([0, 2, 0], [0.05, 0, 0]))])
    depth[0, :4, :4] = 0
    small, K_small = depth_sources.resize_depth(depth, np.repeat(K[None], 2, 0), (H // 2, W // 2))
    assert np.all(small[0, :2, :2] == 0) and small[0, 5, 5] > 0
    assert np.allclose(K_small[0], scale_K(K, 0.5))
    frames = np.array([40, 41])
    depth_sources.save_model_depth(tmp_path / "depth_x", small, K_small, frames, dict(model="test"))
    loaded, K_loaded = io.load_model_depth(tmp_path / "depth_x", frames[1:])
    assert np.allclose(loaded[0], small[1], atol=2e-3) and np.allclose(K_loaded[0], K_small[1])


# ------------------------------------------------------------------ ICP
def _pair(planes=CORNER, noise=0.0):
    T_a, T_b = pose([0, 0, 0], [0, 0, 0]), pose([2, -3, 1], [0.05, 0.02, 0.03])
    rng = np.random.default_rng(1)
    clouds = [icp.depth_cloud(render(T, planes) + rng.normal(0, noise, (H, W)), K) for T in (T_a, T_b)]
    return clouds[0], clouds[1], np.linalg.inv(T_b) @ T_a


def test_depth_cloud_normals_face_the_camera_and_skip_discontinuities():
    depth = render(pose([0, 0, 0], [0, 0, 0]), WALL)
    depth[80:, 120:] = 1.0                                      # a box in front of the wall
    cloud = icp.depth_cloud(depth, K)
    assert np.allclose(cloud.normals[40, 40], [0, 0, -1], atol=1e-6)
    assert not cloud.valid[80, 160] and not cloud.valid[120, 120] and cloud.valid[120, 160]
    assert not cloud.valid[0].any()
    far = icp.depth_cloud(depth, K, params=icp.ICPParams(max_depth_m=2.0))
    assert not far.valid[40, 40] and far.valid[120, 160]


def test_icp_recovers_a_small_perturbation():
    source, target, T_true = _pair(noise=0.002)
    T_init = pose([0.5, -0.4, 0.3], [0.01, -0.008, 0.006]) @ T_true
    T, record = icp.refine_pair(source, target, T_init)
    assert record["accepted"] and record["converged"]
    assert record["rmse1"] < record["rmse0"]
    dt0, dr0 = icp.pose_change(T_true, T_init)
    dt1, dr1 = icp.pose_change(T_true, T)
    assert dt0 > 0.01 and dt1 < 0.001 and dr1 < 0.05
    assert record["dt_m"] == pytest.approx(dt0, abs=0.002)


def test_icp_leaves_a_correct_pose_alone():
    source, target, T_true = _pair()
    T, record = icp.refine_pair(source, target, T_true)
    dt, dr = icp.pose_change(T_true, T)
    assert dt < 5e-4 and dr < 0.02


def test_guard_rejects_an_update_that_moves_too_far():
    source, target, T_true = _pair()
    T_init = pose([0.5, -0.4, 0.3], [0.01, -0.008, 0.006]) @ T_true
    T, record = icp.refine_pair(source, target, T_init, guard=icp.ICPGuard(max_dt_m=0.005))
    assert not record["accepted"] and record["reason"] == "pose_jump"
    assert T is T_init
    assert record["dt_m"] > 0.005                              # what ICP proposed is still reported


def test_guard_rejects_a_bad_start_and_too_little_overlap():
    source, target, T_true = _pair()
    lost = pose([25, 0, 0], [0.0, 0.0, 0.0]) @ T_true         # far outside the correspondence gate
    T, record = icp.refine_pair(source, target, lost)
    assert not record["accepted"] and T is lost
    assert record["reason"] in ("too_few_matches", "low_overlap", "overlap_drop", "rmse_rise", "pose_jump")
    T, record = icp.refine_pair(source, target, np.full((4, 4), np.nan))
    assert record["reason"] == "non_finite_init"
    empty = icp.depth_cloud(np.zeros((H, W), np.float32), K)
    T, record = icp.refine_pair(empty, target, T_true)
    assert record["reason"] == "too_few_matches" and T is T_true


def test_icp_does_not_slide_along_a_single_plane():
    source, target, T_true = _pair(WALL)
    slide = np.eye(4)
    slide[:3, 3] = [0.01, 0.01, 0.0]                           # motion inside the wall's plane
    T_init = slide @ T_true
    T, _ = icp.icp_pair(source, target, T_init)
    dt, dr = icp.pose_change(T_init, T)
    assert dt < 1e-3 and dr < 0.01                             # unobservable, so left untouched


def test_refine_trajectory_improves_a_noisy_chain_and_keeps_rejected_pairs():
    n = 7
    T_true = smooth_trajectory(n, turn_deg=6.0, length=0.25)
    depth = np.stack([render(t) for t in T_true])
    Ks = np.repeat(K[None], n, 0)
    pairs = [dict(a=((b - 1) // 3) * 3, b=b, failed=False) for b in range(1, n)]
    rng = np.random.default_rng(2)
    noisy = np.repeat(np.eye(4)[None], n, 0)
    for p in pairs:
        wrong = pose(rng.normal(0, 0.2, 3), rng.normal(0, 0.004, 3))
        T_ab = wrong @ np.linalg.inv(T_true[p["b"]]) @ T_true[p["a"]]
        noisy[p["b"]] = noisy[p["a"]] @ np.linalg.inv(T_ab)
    times = np.arange(n) / 30.0
    refined, info = icp.refine_trajectory(depth, Ks, None, noisy, pairs, times)
    error = lambda T: np.linalg.norm(T[:, :3, 3] - T_true[:, :3, 3], axis=1).max()  # noqa: E731
    assert info["n_pairs"] == n - 1 and info["n_accepted"] == n - 1
    assert error(refined) < 0.2 * error(noisy)
    assert info["median_dt_mm"] > 1.0 and info["runtime_s"] > 0
    same, info = icp.refine_trajectory(depth, Ks, None, noisy, pairs, times,
                                       guard=icp.ICPGuard(max_dt_m=0.0, max_dr_deg=0.0))
    assert info["n_accepted"] == 0 and info["reject_reasons"] == {"pose_jump": n - 1}
    assert np.allclose(same, noisy, atol=1e-12)


# ------------------------------------------------------------------ tracker swap
def test_tracker_coordinates_round_trip():
    uv = np.array([[0.0, 0.0], [1919.0, 1439.0], [100.5, 7.25]])
    xy = trackers.to_net(uv, (1440, 1920), (256, 256))
    assert np.allclose(xy[0], [0.5 * 256 / 1920, 0.5 * 256 / 1440])
    assert np.allclose(trackers.from_net(xy, (1440, 1920), (256, 256)), uv)


def test_assemble_tracks_has_the_same_meaning_as_the_cotracker_tracks():
    n, p, rgb_hw, net_hw = 6, 3, (120, 160), (60, 80)
    start = np.array([0, 2, 5])
    uv_query = np.array([[10.0, 20.0], [50.0, 60.0], [100.0, 30.0]])
    xy = np.tile(trackers.to_net(uv_query + 4.0, rgb_hw, net_hw)[None], (n, 1, 1))
    occlusion = np.full((n, p), -10.0)                        # confidently unoccluded ...
    occlusion[4, 0] = 10.0                                     # ... except one observation
    tracks = trackers.assemble_tracks(xy, occlusion, np.full((n, p), -10.0), uv_query, start,
                                      rgb_hw, net_hw, np.arange(100, 100 + n), dict(tracker="x"))
    before = np.arange(n)[:, None] < start[None]
    assert not tracks.vis[before].any() and np.all(tracks.conf[before] == 0)
    assert np.allclose(tracks.uv[1, 1], uv_query[1]) and np.allclose(tracks.uv[3, 1], uv_query[1] + 4.0)
    assert np.allclose(tracks.uv[start, np.arange(p)], uv_query) and tracks.vis[start, np.arange(p)].all()
    assert not tracks.vis[4, 0] and tracks.vis[3, 0]
    uv_back, start_back = trackers.query_set(tracks)
    assert np.allclose(uv_back, uv_query) and np.array_equal(start_back, start)
    assert tracks.meta == {"tracker": "x"} and tracks.frame_idx[0] == 100


def test_unknown_tracker_is_refused_before_any_model_is_loaded():
    with pytest.raises(ValueError):
        trackers.track_queries([np.zeros((8, 8, 3), np.uint8)], np.zeros((1, 2)), np.zeros(1, int), "sift")


def _synthetic_segment(n=12, p=120):
    """A wall seen by a moving camera: exact tracks, LiDAR-like depth, the true poses."""
    T = smooth_trajectory(n, turn_deg=6.0, length=0.3)
    K_rgb = scale_K(K, 4)
    rng = np.random.default_rng(3)
    xy = rng.uniform(-0.8, 0.8, (p, 2))
    X_w = np.column_stack([xy, np.full(p, 3.0)])
    uv = np.zeros((n, p, 2), np.float32)
    for i in range(n):
        X_c = world_to_camera(T[i], X_w)
        uv[i] = (X_c[:, :2] / X_c[:, 2:]) @ K_rgb[:2, :2].T + K_rgb[:2, 2]
    frames = np.arange(n)
    tracks = Tracks(uv, np.ones((n, p), bool), np.ones((n, p)), np.zeros(p, int), frames, dict(tracker="a"))
    data = pipeline.SegmentData(
        capture="synthetic", segment="seg", capture_cfg=dict(name="synthetic", depth={}),
        frame_idx=frames, timestamps=frames / 30.0, tracks=tracks,
        depth=np.stack([render(t, WALL) for t in T]), K_depth=np.repeat(K[None], n, 0),
        K_rgb=np.repeat(K_rgb[None], n, 0), conf=None, K_conf=None, T_wc_arkit=T, depth_source="lidar")
    return data, T


def test_pipeline_runs_on_swapped_tracks_file(tmp_path):
    """A second tracks file selected by the ``tracks`` config key, or by replacing
    ``SegmentData.tracks``, flows through the unchanged pipeline."""
    data, T = _synthetic_segment()
    good, rng = data.tracks, np.random.default_rng(4)
    worse = Tracks(good.uv + rng.normal(0, 1.5, good.uv.shape).astype(np.float32), good.vis, good.conf,
                   good.query_frame, good.frame_idx, dict(tracker="b"))
    save_tracks(tmp_path / "tracks_b.npz", worse)
    assert pipeline.load_config({"tracks": str(tmp_path / "tracks_b.npz")})["tracks"].endswith("tracks_b.npz")
    swapped = dataclasses.replace(data, tracks=load_tracks(tmp_path / "tracks_b.npz"))
    error = lambda r: np.linalg.norm(r.T_wc[:, :3, 3] - T[:, :3, 3], axis=1).max()  # noqa: E731
    result_a, result_b = pipeline.run_on_data(data), pipeline.run_on_data(swapped)
    assert error(result_a) < 1e-3 < error(result_b) < 0.05
    assert result_b.info["n_failed_pairs"] == 0


# ------------------------------------------------------------------ the experiment scripts
def test_exp_trackers_keeps_the_from_scratch_run_apart(tmp_path, monkeypatch, capsys):
    """Variants are included only if their file exists; the re-tracked run (other query
    points) gets its own section and is in no wins / losses table."""
    data, _ = _synthetic_segment()
    present = {"tracks.npz", "tracks_cotracker3_offline.npz", "tracks_tapir.npz", "tracks_fromscratch.npz"}

    def fake_load(capture, segment, overrides):
        if overrides["tracks"] not in present:
            raise FileNotFoundError(overrides["tracks"])
        return data

    monkeypatch.setattr(exp_trackers, "load_segment", fake_load)
    monkeypatch.setattr(exp_trackers, "load_references", lambda *args: {})
    variants = {**exp_trackers.VARIANTS, exp_trackers.FROM_SCRATCH: exp_trackers.FROM_SCRATCH_FILE}
    rows = exp_trackers.run_segment("synthetic", "seg", variants)
    assert [r["variant"] for r in rows] == ["cotracker3", "cotracker3_offline", "tapir", "cotracker3_fromscratch"]
    assert "locotrack skipped" in capsys.readouterr().out
    for i, row in enumerate(rows):                       # distinct numbers so that wins can be counted
        row["ate_pgt_cm"] = 4.0 - i
    exp_trackers.write_markdown("synthetic", rows, tmp_path / "trackers.md")
    text = (tmp_path / "trackers.md").read_text()
    main, apart = text.split("## Re-tracked from scratch")
    assert "cotracker3_fromscratch" not in main and exp_trackers.FROM_SCRATCH_LABEL in apart
    assert "| cotracker3 (cached) | 4.00 |" in apart
    assert "| cotracker3_offline | 1 / 0 of 1" in main and "| tapir | 1 / 0 of 1" in main
    assert "among the offline trackers" in main and "locotrack" not in main.split("## Pose accuracy")[1]

    present.discard("tracks_fromscratch.npz")            # absent: no message, no section
    rows = exp_trackers.run_segment("synthetic", "seg", variants)
    assert "fromscratch" not in capsys.readouterr().out
    exp_trackers.write_markdown("synthetic", rows, tmp_path / "trackers.md")
    assert "Re-tracked from scratch" not in (tmp_path / "trackers.md").read_text()


def test_exp_depth_adds_the_large_model_variants_only_when_its_depth_exists(tmp_path, monkeypatch):
    data, _ = _synthetic_segment()
    too_far = dataclasses.replace(data, depth=data.depth / 0.8, depth_source="depth_vda_large")

    def fake_load(capture, segment, overrides=None):
        source = (overrides or {}).get("depth", {}).get("source", "lidar")
        if source == "lidar":
            return data
        if source == "depth_vda_large":
            return too_far
        raise FileNotFoundError(source)

    monkeypatch.setattr(exp_depth, "load_segment", fake_load)
    monkeypatch.setattr(exp_depth, "load_references", lambda *args: {})
    lidar, variants, alignment = exp_depth.load_variants("synthetic", "seg")
    assert list(variants) == ["lidar", "vda_large_raw", "vda_large_clip", "vda_large_frame"]
    assert alignment["vda_large_clip"]["clip_scale"] == pytest.approx(0.8, rel=2e-3)
    assert np.allclose(variants["vda_large_frame"].depth, data.depth, rtol=5e-3)
    assert set(exp_depth.USES_LIDAR) >= {name for _, (raw, aligned) in exp_depth.VDA_MODELS.items()
                                         for name in (raw, *aligned)}
    rows, accuracy = exp_depth.run_segment("synthetic", "seg")
    assert [r["variant"] for r in accuracy] == ["vda_large_raw", "vda_large_clip", "vda_large_frame"]
    assert accuracy[0]["ratio"] == pytest.approx(1.25, rel=2e-3)
    exp_depth.write_markdown("synthetic", rows, accuracy, tmp_path / "depth.md")
    text = (tmp_path / "depth.md").read_text()
    assert "| vda_large_frame | yes (1 scale per frame) |" in text and "| vda_raw |" not in text
    assert "too large" not in text and "size ratio only when the two paths have the same shape" in text
