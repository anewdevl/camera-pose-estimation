import numpy as np
import pytest

from dtp.chaining import chain, pair_list, solve_frame_pair
from helpers import smooth_trajectory, world_to_camera


def _scene(n=31, p=80, seed=0):
    rng = np.random.default_rng(seed)
    T = smooth_trajectory(n)
    X_w = rng.uniform(-2, 2, (p, 3)) + [0, 0, 4]
    X = np.stack([world_to_camera(T[i], X_w) for i in range(n)])
    return T, X, np.ones((n, p), bool)


def test_pair_lists():
    assert pair_list(5, "consecutive") == [(0, 1), (1, 2), (2, 3), (3, 4)]
    assert pair_list(5, "consecutive", step=2) == [(0, 1), (0, 2), (1, 3), (2, 4)]
    assert pair_list(8, "keyframe", kf_step=3) == [(0, 1), (0, 2), (0, 3), (3, 4), (3, 5), (3, 6), (6, 7)]
    with pytest.raises(ValueError):
        pair_list(5, "anchor")


@pytest.mark.parametrize("mode", ["consecutive", "keyframe"])
@pytest.mark.parametrize("method", ["kabsch", "ransac_kabsch"])
def test_chain_recovers_a_synthetic_trajectory(mode, method):
    T, X, valid = _scene()
    T_est, info = chain(X, valid, mode=mode, kf_step=5, solver=dict(method=method, iters=20))
    assert np.allclose(T_est, T, atol=1e-9)
    assert info["n_failed_pairs"] == 0 and len(info["pairs"]) == len(T) - 1
    assert info["pairs"][6]["a"] == (5 if mode == "keyframe" else 6)


def test_only_points_valid_in_both_frames_are_used():
    T, X, valid = _scene()
    X[3, :40] += 1.0          # corrupt half the points of frame 3 ...
    valid[3, :40] = False     # ... and mark them unusable
    T_est, info = chain(X, valid, mode="consecutive", solver=dict(method="kabsch"))
    assert np.allclose(T_est, T, atol=1e-9)
    assert info["pairs"][2]["n_points"] == 40 and info["valid_per_frame"][3] == 40


def test_failed_pair_is_flagged_and_predicted_at_constant_velocity():
    T, X, valid = _scene()
    valid[10, 4:] = False     # frame 10 keeps 4 points: fewer than min_inliers
    T_est, info = chain(X, valid, mode="consecutive", solver=dict(method="kabsch", min_inliers=6))
    assert info["failed_frames"] == [10, 11] and info["n_failed_pairs"] == 2
    record = info["pairs"][9]
    assert record["failed"] and record["failure_reason"] == "too_few_points"
    assert record["fallback"] == "constant_velocity" and record["n_points"] == 4
    # the guess continues the previous motion, so it stays close on a smooth path
    assert np.linalg.norm(T_est[10, :3, 3] - T[10, :3, 3]) < 5e-3
    # in keyframe mode the neighbours of frame 10 do not depend on it
    T_kf, info_kf = chain(X, valid, mode="keyframe", kf_step=4, solver=dict(method="kabsch"))
    assert info_kf["failed_frames"] == [10] and np.allclose(T_kf[11:], T[11:], atol=1e-9)


def test_first_frame_failure_holds_the_pose():
    _, X, valid = _scene(n=3)
    valid[1] = False
    T_est, info = chain(X, valid, mode="consecutive")
    assert info["pairs"][0]["fallback"] == "hold" and np.array_equal(T_est[1], np.eye(4))


def test_solve_frame_pair_record():
    T, X, valid = _scene()
    T_ab, record = solve_frame_pair(X, valid, 0, 5, dict(method="ransac_kabsch", iters=10))
    assert np.allclose(T_ab, np.linalg.inv(T[5]) @ T[0], atol=1e-9)
    assert record["inlier_count"] == 80 and record["inlier_ratio"] == 1.0 and not record["failed"]
