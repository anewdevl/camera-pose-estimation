"""End-to-end smoke test on a synthetic scene (no files, no model): a camera moving in
front of a tilted wall, with depth maps rendered analytically and perfect tracks."""
import json

import numpy as np
import pytest

from dtp import io, pipeline
from dtp.geometry import scale_K
from dtp.tracks import Tracks
from helpers import random_pose, smooth_trajectory, world_to_camera

N, P = 24, 150
H_D, W_D, SCALE = 60, 80, 4
K_DEPTH = np.array([[70.0, 0, 39.5], [0, 70.0, 29.5], [0, 0, 1]])
K_RGB = scale_K(K_DEPTH, SCALE)
PLANE_N, PLANE_D = np.array([0.3, 0.1, 1.0]), 3.0        # the wall: n . X = d (world frame)


def _render_depth(T_wc: np.ndarray) -> np.ndarray:
    """z-depth of the wall for every depth pixel of a camera."""
    v, u = np.mgrid[0:H_D, 0:W_D]
    rays = np.stack([u, v, np.ones_like(u)], -1).reshape(-1, 3) @ np.linalg.inv(K_DEPTH).T
    rays_w = rays @ T_wc[:3, :3].T
    t = (PLANE_D - PLANE_N @ T_wc[:3, 3]) / (rays_w @ PLANE_N)
    return t.reshape(H_D, W_D).astype(np.float32)        # rays have z = 1, so t is the z-depth


def _synthetic_segment() -> tuple[pipeline.SegmentData, np.ndarray]:
    rng = np.random.default_rng(0)
    T = smooth_trajectory(N, turn_deg=8.0, length=0.4)
    xy = rng.uniform(-1.0, 1.0, (P, 2)) * [1.2, 0.9] + [0.2, 0.0]
    X_w = np.column_stack([xy, (PLANE_D - xy @ PLANE_N[:2]) / PLANE_N[2]])
    uv = np.zeros((N, P, 2), np.float32)
    for i in range(N):
        X_c = world_to_camera(T[i], X_w)
        uv[i] = (X_c[:, :2] / X_c[:, 2:]) @ K_RGB[:2, :2].T + K_RGB[:2, 2]
    frames = np.arange(500, 500 + N)
    tracks = Tracks(uv, np.ones((N, P), bool), np.ones((N, P)), np.zeros(P, int), frames)
    capture_cfg = dict(name="synthetic", depth=dict(min_conf=2, max_depth=4.5))
    world = random_pose(rng)                              # ARKit has its own world frame
    data = pipeline.SegmentData(
        capture="synthetic", segment="seg", capture_cfg=capture_cfg, frame_idx=frames,
        timestamps=frames / 30.0, tracks=tracks, depth=np.stack([_render_depth(t) for t in T]),
        K_depth=np.repeat(K_DEPTH[None], N, 0), K_rgb=np.repeat(K_RGB[None], N, 0),
        conf=np.full((N, H_D, W_D), 2, np.uint8), K_conf=np.repeat(K_DEPTH[None], N, 0),
        T_wc_arkit=world @ T, depth_source="lidar")
    return data, T


def test_default_config_is_the_documented_setting():
    cfg = pipeline.load_config()
    assert cfg["solver"] == dict(method="ransac_kabsch", refit=True, thresh=0.03, iters=256,
                                 min_inliers=6, seed=0)
    assert cfg["chaining"] == dict(mode="keyframe", kf_step=5, step=1)
    assert cfg["depth"]["source"] == "lidar" and cfg["tracks"] == "tracks.npz"
    resolved = pipeline.resolve_config(cfg, dict(depth=dict(min_conf=1, max_depth=4.0)))
    assert resolved["filters"] == dict(visibility=True, track_conf_min=None, depth_min=0.0,
                                       depth_max=4.0, lidar_conf_min=1, edge_tol=0.05,
                                       edge_band_m=None)
    assert cfg["filters"]["depth_max"] == "capture"       # the input is left alone


def test_config_overrides_merge_and_reject_typos(tmp_path):
    cfg = pipeline.load_config({"solver": {"refit": False}, "tracks": "other.npz"})
    assert cfg["solver"]["refit"] is False and cfg["solver"]["iters"] == 256
    assert cfg["tracks"] == "other.npz"
    path = tmp_path / "consecutive.json"
    path.write_text(json.dumps({"chaining": {"mode": "consecutive"}}))
    assert pipeline.load_config(path)["chaining"] == dict(mode="consecutive", kf_step=5, step=1)
    with pytest.raises(KeyError):
        pipeline.load_config({"solvers": {}})
    with pytest.raises(KeyError):
        pipeline.load_config({"solver": {"treshold": 0.1}})


@pytest.mark.parametrize("override", [
    None,
    {"chaining": {"mode": "consecutive"}},
    {"solver": {"method": "kabsch"}},
    {"solver": {"refit": False, "iters": 64}},
    {"filters": {"visibility": False, "depth_max": None, "lidar_conf_min": None, "edge_tol": None}},
    {"depth": {"sampling": "nearest"}, "solver": {"thresh": 0.08}},
])
def test_pipeline_recovers_the_synthetic_trajectory(override):
    data, T_true = _synthetic_segment()
    result = pipeline.run_on_data(data, override)
    assert result.T_wc.shape == (N, 4, 4) and np.array_equal(result.T_wc[0], np.eye(4))
    assert result.info["n_failed_pairs"] == 0
    nearest = bool(override) and override.get("depth", {}).get("sampling") == "nearest"
    tolerance = 0.05 if nearest else 0.01                 # nearest-pixel depth is coarser
    assert np.linalg.norm(result.T_wc[:, :3, 3] - T_true[:, :3, 3], axis=1).max() < tolerance
    assert result.valid.shape == (N, P) and result.kept["combined"] > 0.5

    sampled = T_true[::4].copy()
    sampled[:, :3, 3] *= 2.0                              # a sampled reference at another scale
    refs = {"model": io.Reference("model", sampled, data.frame_idx[::4], metric=False,
                                  kind="pseudo_gt"),
            "arkit": io.Reference("arkit", data.T_wc_arkit, data.frame_idx, True, "arkit")}
    metrics = pipeline.evaluate(result, refs)
    extra = {"kind", "metric_scale_source"}
    assert set(metrics["arkit"]) == {"se3", "sim3"} | extra and set(metrics["model"]) == {"sim3"} | extra
    assert metrics["arkit"]["metric_scale_source"] == "metric"
    # the non-metric model is twice the true size: its frame is made metric through ARKit
    assert metrics["model"]["metric_scale_source"] == "arkit_sim3"
    assert abs(metrics["model"]["sim3"]["metric_scale"] - 0.5) < 1e-6
    assert metrics["model"]["sim3"]["ate_rmse_cm"] < 100 * tolerance
    assert metrics["arkit"]["se3"]["ate_rmse_cm"] < 100 * tolerance
    assert metrics["model"]["sim3"]["n_frames"] == 6
    assert abs(metrics["model"]["sim3"]["scale"] - 2.0) < 0.1
    json.dumps(metrics)                                   # everything is serialisable


def test_filters_change_what_reaches_the_solver():
    data, _ = _synthetic_segment()
    data.tracks.vis[:, :50] = False
    data.conf[:, :, :20] = 0
    default = pipeline.run_on_data(data)
    everything = pipeline.run_on_data(data, {"filters": {"visibility": False, "lidar_conf_min": None}})
    assert not default.valid[:, :50].any() and everything.valid[:, :50].any()
    assert default.valid.sum() < everything.valid.sum()
    assert default.kept["visibility"] < 0.7 and "visibility" not in everything.kept


def test_model_depth_without_confidence_map():
    data, T_true = _synthetic_segment()
    data.conf, data.K_conf = None, None
    result = pipeline.run_on_data(data)
    assert np.linalg.norm(result.T_wc[:, :3, 3] - T_true[:, :3, 3], axis=1).max() < 0.01
    assert result.kept["lidar_confidence"] == 1.0


def test_save_result_writes_to_results(tmp_path, monkeypatch):
    monkeypatch.setattr(io, "REPO_ROOT", tmp_path)
    data, _ = _synthetic_segment()
    result = pipeline.run_on_data(data)
    refs = {"arkit": io.Reference("arkit", data.T_wc_arkit, data.frame_idx, True, "arkit")}
    folder = pipeline.save_result(result, pipeline.evaluate(result, refs), tag="unit")
    assert folder == tmp_path / "results" / "synthetic" / "seg"
    with np.load(folder / "traj_unit.npz") as z:
        assert np.array_equal(z["T_wc"], result.T_wc) and np.array_equal(z["frame_idx"], data.frame_idx)
        assert json.loads(str(z["info"]))["config"]["chaining"]["mode"] == "keyframe"
    saved = json.loads((folder / "metrics_unit.json").read_text())
    assert saved["references"]["arkit"]["se3"]["n_frames"] == N


def test_missing_tracks_give_a_clear_error():
    with pytest.raises(FileNotFoundError, match="scripts/track.py"):
        pipeline.load_segment("cap01_14pro", "easy", {"tracks": "does_not_exist.npz"})


def test_without_metric_poses_errors_stay_in_reference_units():
    data, T_true = _synthetic_segment()
    sampled = T_true[::4].copy()
    sampled[:, :3, 3] *= 2.0
    refs = {"model": io.Reference("model", sampled, data.frame_idx[::4], metric=False, kind="pseudo_gt")}
    metrics = pipeline.evaluate(pipeline.run_on_data(data), refs)
    assert metrics["model"]["metric_scale_source"] == "none"
    assert metrics["model"]["sim3"]["metric_scale"] == 1.0
    assert metrics["model"]["sim3"]["translation_units"] == "reference (non-metric)"
