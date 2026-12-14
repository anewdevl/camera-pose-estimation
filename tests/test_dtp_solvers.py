import numpy as np
import pytest

from dtp.solvers import kabsch, ransac_kabsch, residuals, solve_pair, umeyama
from helpers import random_pose


def _pairs(rng, n=60, noise=0.0):
    T = random_pose(rng)
    Xa = rng.uniform(-1, 1, (n, 3)) + [0, 0, 3]
    Xb = Xa @ T[:3, :3].T + T[:3, 3] + noise * rng.normal(size=(n, 3))
    return T, Xa, Xb


def test_kabsch_recovers_exact_transform():
    rng = np.random.default_rng(0)
    T, Xa, Xb = _pairs(rng)
    assert np.allclose(kabsch(Xa, Xb), T, atol=1e-12)
    assert residuals(kabsch(Xa, Xb), Xa, Xb).max() < 1e-12


def test_kabsch_planar_points_are_fine():
    rng = np.random.default_rng(1)
    T, Xa, _ = _pairs(rng)
    Xa[:, 2] = 2.0
    Xb = Xa @ T[:3, :3].T + T[:3, 3]
    assert np.allclose(kabsch(Xa, Xb), T, atol=1e-12)


def test_kabsch_never_returns_a_reflection():
    rng = np.random.default_rng(2)
    Xa = rng.normal(size=(40, 3)) * [3, 2, 1]
    Xb = Xa * [1, 1, -1]  # a mirror image: the unconstrained least-squares optimum is a reflection
    T = kabsch(Xa, Xb)
    assert np.isclose(np.linalg.det(T[:3, :3]), 1.0)
    assert np.allclose(T[:3, :3].T @ T[:3, :3], np.eye(3), atol=1e-12)
    # it is still the best *rotation*: no other rotation fits better
    best = np.sum(residuals(T, Xa, Xb) ** 2)
    for _ in range(200):
        other = random_pose(rng, angle_deg=180.0, shift=0.0)
        assert best <= np.sum(residuals(other, Xa, Xb) ** 2) + 1e-9
    # a properly rotated copy is recovered exactly even when the points are mirrored first
    T_true = random_pose(rng)
    assert np.allclose(kabsch(Xb, Xb @ T_true[:3, :3].T + T_true[:3, 3]), T_true, atol=1e-12)


def test_umeyama_recovers_scale():
    rng = np.random.default_rng(3)
    T, Xa, _ = _pairs(rng)
    Xb = 2.5 * Xa @ T[:3, :3].T + T[:3, 3]
    R, t, s = umeyama(Xa, Xb, with_scale=True)
    assert np.isclose(s, 2.5) and np.allclose(R, T[:3, :3]) and np.allclose(t, T[:3, 3])
    assert umeyama(Xa, Xb)[2] == 1.0


def test_degenerate_input_raises():
    line = np.outer(np.arange(5.0), [1, 2, 3])
    with pytest.raises(ValueError):
        kabsch(line, line)
    with pytest.raises(ValueError):
        kabsch(np.zeros((2, 3)), np.zeros((2, 3)))


def test_ransac_ignores_outliers_where_plain_kabsch_does_not():
    rng = np.random.default_rng(4)
    T, Xa, Xb = _pairs(rng, n=200, noise=0.002)
    bad = rng.choice(200, 60, replace=False)
    Xb[bad] += rng.uniform(0.2, 1.0, (60, 3))
    T_ransac, inliers, info = ransac_kabsch(Xa, Xb, thresh=0.03, iters=200, seed=0)
    assert not inliers[bad].any() and inliers.sum() == 140
    assert np.abs(T_ransac - T).max() < 2e-3
    assert np.abs(kabsch(Xa, Xb) - T).max() > 5e-2
    assert info["n_hypotheses"] > 0 and info["refit_rounds"] >= 1


def test_refit_improves_on_the_minimal_sample():
    rng = np.random.default_rng(5)
    errors = {True: [], False: []}
    for trial in range(10):
        T, Xa, Xb = _pairs(rng, n=150, noise=0.005)
        for refit in (True, False):
            T_est, _, info = ransac_kabsch(Xa, Xb, thresh=0.03, iters=50, refit=refit, seed=trial)
            errors[refit].append(np.linalg.norm(T_est[:3, 3] - T[:3, 3]))
            assert (info["refit_rounds"] > 0) == refit
    assert np.mean(errors[True]) < 0.5 * np.mean(errors[False])


def test_ransac_is_deterministic_and_seed_dependent():
    rng = np.random.default_rng(6)
    _, Xa, Xb = _pairs(rng, n=100, noise=0.01)
    a = ransac_kabsch(Xa, Xb, refit=False, seed=1)[0]
    assert np.array_equal(a, ransac_kabsch(Xa, Xb, refit=False, seed=1)[0])
    assert not np.array_equal(a, ransac_kabsch(Xa, Xb, refit=False, seed=2)[0])


def test_ransac_without_consensus_raises():
    rng = np.random.default_rng(7)
    with pytest.raises(RuntimeError):
        ransac_kabsch(rng.normal(size=(30, 3)), rng.normal(size=(30, 3)), thresh=1e-4, iters=30)


def test_solve_pair_dispatch():
    rng = np.random.default_rng(8)
    T, Xa, Xb = _pairs(rng)
    for kw in (dict(method="kabsch"), dict(method="ransac_kabsch"),
               dict(method="ransac_kabsch", refit=False)):
        T_est, inliers = solve_pair(Xa, Xb, **kw)
        assert np.allclose(T_est, T, atol=1e-9) and inliers.all()
    with pytest.raises(ValueError):
        solve_pair(Xa, Xb, method="icp")
