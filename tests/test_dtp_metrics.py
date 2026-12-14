import numpy as np
import pytest

from dtp.metrics import (align, align_on_prefix, ate_rmse, drift, evaluate_trajectory,
                         match_frames, path_length, reference_metric_scale, rpe)
from helpers import random_pose, smooth_trajectory


def _moved(T, G, s=1.0):
    """The same trajectory expressed in another world frame G and scaled by s."""
    out = G @ T
    out[:, :3, 3] = s * (T[:, :3, 3] @ G[:3, :3].T) + G[:3, 3]
    return out


def test_se3_alignment_recovers_a_rigid_change_of_world():
    ref = smooth_trajectory(40)
    est = _moved(ref, random_pose(np.random.default_rng(0)))
    aligned, s = align(est, ref, "se3")
    assert s == 1.0 and np.allclose(aligned, ref, atol=1e-10)
    assert ate_rmse(est, ref, "se3") < 1e-10


def test_sim3_alignment_recovers_scale():
    ref = smooth_trajectory(40)
    est = _moved(ref, random_pose(np.random.default_rng(1)), s=0.4)
    aligned, s = align(est, ref, "sim3")
    assert np.isclose(s, 2.5) and np.allclose(aligned, ref, atol=1e-10)
    assert ate_rmse(est, ref, "sim3") < 1e-10
    assert ate_rmse(est, ref, "se3") > 0.05  # a rigid fit cannot absorb the scale


def test_alignment_of_a_straight_line_uses_orientations():
    ref = np.repeat(np.eye(4)[None], 10, axis=0)
    ref[:, 0, 3] = np.linspace(0, 1, 10)
    est = _moved(ref, random_pose(np.random.default_rng(2)))
    assert np.allclose(align(est, ref, "se3")[0], ref, atol=1e-9)


def test_ate_of_a_known_offset():
    ref = smooth_trajectory(30)
    est = ref.copy()
    est[::2, 1, 3] += 0.02
    est[1::2, 1, 3] -= 0.02
    assert np.isclose(ate_rmse(est, ref, "se3"), 0.02, atol=1e-3)


def test_rpe_zero_for_identical_motion_and_known_otherwise():
    ref = smooth_trajectory(30)
    est = _moved(ref, random_pose(np.random.default_rng(3)))
    r = rpe(est, ref, delta=1)  # RPE does not care about the world frame
    assert r["n_pairs"] == 29 and r["trans_rmse"] < 1e-10 and r["rot_rmse_deg"] < 1e-6
    still = np.repeat(np.eye(4)[None], 5, axis=0)
    moving = still.copy()
    moving[:, 0, 3] = 0.1 * np.arange(5)
    assert np.isclose(rpe(moving, still, 1)["trans_rmse"], 0.1)
    assert np.isclose(rpe(moving, still, 3)["trans_rmse"], 0.3)
    with pytest.raises(ValueError):
        rpe(moving, still, 5)


def test_match_frames():
    i_est, i_ref = match_frames(np.arange(100, 150), np.array([90, 100, 110, 149, 160]))
    assert i_est.tolist() == [0, 10, 49] and i_ref.tolist() == [1, 2, 3]


def test_drift_grows_from_zero_and_is_a_percentage_of_path():
    ref = np.repeat(np.eye(4)[None], 101, axis=0)
    ref[:, 0, 3] = np.linspace(0, 2, 101)           # 2 m straight path
    est = ref.copy()
    est[:, 1, 3] = 0.05 * np.maximum(np.linspace(-0.25, 1, 101), 0)  # slides sideways later on
    d = drift(est, ref, k=10)
    assert d["trans_err_cm"][:10].max() < 1e-9
    assert np.isclose(d["final_trans_cm"], 5.0) and np.isclose(d["path_length_m"], 2.0)
    assert np.isclose(d["final_trans_pct"], 2.5)
    assert np.isclose(path_length(ref), 2.0)
    assert np.allclose(align_on_prefix(est, ref, 10), est)


def test_evaluate_trajectory_on_a_sampled_reference():
    full = smooth_trajectory(450, length=3.0)
    frames = np.arange(1000, 1450)
    sampled = np.round(np.linspace(0, 449, 45)).astype(int)
    ref = _moved(full[sampled], random_pose(np.random.default_rng(4)), s=0.3)
    m = evaluate_trajectory(full, frames, ref, frames[sampled], "sim3", fps=30.0)
    assert m["n_frames"] == 45 and np.isclose(m["scale"], 0.3)
    assert m["ate_rmse_cm"] < 1e-6
    assert m["rpe_step"]["delta_samples"] == 1 and m["rpe_step"]["n_pairs"] == 44
    assert m["rpe_1s"]["delta_samples"] == 3 and 29 <= m["rpe_1s"]["delta_frames"] <= 31
    assert m["rpe_1s"]["trans_rmse_cm"] < 1e-6 and m["drift"]["final_trans_pct"] < 1e-6


def _noisy_estimate(ref: np.ndarray, seed: int = 0) -> np.ndarray:
    """A metric estimate of ``ref``: another world frame, plus drift-like position error."""
    rng = np.random.default_rng(seed)
    est = _moved(ref, random_pose(rng))
    est[:, :3, 3] += 0.03 * np.cumsum(rng.normal(size=(len(ref), 3)), axis=0) / np.sqrt(len(ref))
    return est


def _shrunk(T: np.ndarray, factor: float) -> np.ndarray:
    out = T.copy()
    out[:, :3, 3] *= factor
    return out


def test_a_non_metric_reference_gives_the_same_centimetres_as_its_metric_copy():
    """A reference shrunk to 0.1 of its size, made metric with its own factor, must give
    the same centimetres as the metric reference it was made from."""
    metric_ref = smooth_trajectory(60, length=2.0)
    shrunk_ref = _shrunk(metric_ref, 0.1)
    frames = np.arange(60)
    anchor = _moved(metric_ref, random_pose(np.random.default_rng(9)))    # "ARKit": metric poses
    factor = reference_metric_scale(shrunk_ref, frames, anchor, frames)
    assert np.isclose(factor, 10.0)
    assert reference_metric_scale(shrunk_ref, frames[:2], anchor, frames) is None
    est = _noisy_estimate(metric_ref)
    a = evaluate_trajectory(est, frames, metric_ref, frames, "sim3")
    b = evaluate_trajectory(est, frames, shrunk_ref, frames, "sim3", metric_scale=factor)
    raw = evaluate_trajectory(est, frames, shrunk_ref, frames, "sim3",
                              translation_units="reference (non-metric)")
    assert a["ate_rmse_cm"] > 0.5                          # there is a real error to measure
    assert np.isclose(b["scale"], 0.1 * a["scale"])
    assert np.isclose(a["ate_rmse_cm"], b["ate_rmse_cm"])
    assert np.isclose(raw["ate_rmse_cm"], 0.1 * a["ate_rmse_cm"])       # without the factor
    for key in ("rpe_step", "rpe_1s"):
        assert np.isclose(a[key]["trans_rmse_cm"], b[key]["trans_rmse_cm"])
        assert np.isclose(a[key]["rot_rmse_deg"], b[key]["rot_rmse_deg"])
    for key in ("final_trans_cm", "max_trans_cm", "path_length_m", "final_trans_pct", "final_rot_deg"):
        assert np.isclose(a["drift"][key], b["drift"][key])
    assert (a["metric_scale"], a["translation_units"]) == (1.0, "metres")
    assert np.isclose(b["metric_scale"], 10.0) and b["translation_units"] == "metres"
    assert raw["translation_units"] == "reference (non-metric)"


def test_a_collapsed_estimate_is_not_rewarded():
    """An estimate shrunk to 0.4 of its size has the same shape, so the same Sim3 error in
    centimetres against the same reference; only its fitted scale tells the difference."""
    ref = smooth_trajectory(60, length=2.0)
    frames = np.arange(60)
    est = _noisy_estimate(ref)
    small = _shrunk(est, 0.4)
    for metric_scale, reference in ((1.0, ref), (10.0, _shrunk(ref, 0.1))):
        full = evaluate_trajectory(est, frames, reference, frames, "sim3", metric_scale=metric_scale)
        tiny = evaluate_trajectory(small, frames, reference, frames, "sim3", metric_scale=metric_scale)
        assert np.isclose(tiny["ate_rmse_cm"], full["ate_rmse_cm"])
        assert np.isclose(tiny["rpe_1s"]["trans_rmse_cm"], full["rpe_1s"]["trans_rmse_cm"])
        assert np.isclose(tiny["drift"]["final_trans_cm"], full["drift"]["final_trans_cm"])
        assert np.isclose(tiny["scale"], full["scale"] / 0.4)
    # a rigid (SE3) comparison does charge for the wrong size
    assert evaluate_trajectory(small, frames, ref, frames, "se3")["ate_rmse_cm"] > \
        10 * evaluate_trajectory(est, frames, ref, frames, "se3")["ate_rmse_cm"]
    assert np.isclose(ate_rmse(small, ref, "sim3"), ate_rmse(est, ref, "sim3"))


def test_drift_lengths_use_the_metric_factor():
    ref = np.repeat(np.eye(4)[None], 101, axis=0)
    ref[:, 0, 3] = np.linspace(0, 2, 101)
    est = ref.copy()
    est[:, 1, 3] = 0.05 * np.maximum(np.linspace(-0.25, 1, 101), 0)
    d = drift(est, _shrunk(ref, 0.1), k=10, scale=0.1, metric_scale=10.0)
    assert np.isclose(d["final_trans_cm"], 5.0) and np.isclose(d["path_length_m"], 2.0)
    assert np.isclose(d["final_trans_pct"], 2.5) and np.isclose(d["path_m"][-1], 2.0)
