"""Relative-pose solvers (design question b): rigid alignment of two matched 3D point sets.

Given the same P points seen in camera a (``Xa``) and camera b (``Xb``), find the rigid
transform ``T_ab`` with ``Xb ~= R @ Xa + t``.

* ``kabsch``: the closed-form least-squares answer. Centre both sets, take the SVD of
  their cross-covariance, and read the rotation off it (flipping the last singular
  direction when the SVD would give a reflection). Uses every point, so a few bad
  points (wrong tracks, wrong depth) pull the answer.
* ``ransac_kabsch``: fit Kabsch to many random 3-point samples, keep the hypothesis that
  the most points agree with (within ``thresh`` metres), and optionally re-fit Kabsch on
  those inliers.
* ``umeyama``: the same closed form with an optional scale, used to align trajectories.
"""
from __future__ import annotations

import numpy as np

SOLVER_METHODS = ("kabsch", "ransac_kabsch")


def _check_pairs(Xa, Xb) -> tuple[np.ndarray, np.ndarray]:
    a, b = np.asarray(Xa, dtype=np.float64), np.asarray(Xb, dtype=np.float64)
    if a.ndim != 2 or a.shape[1] != 3 or b.shape != a.shape:
        raise ValueError("Xa and Xb must have matching shape (P, 3)")
    if len(a) < 3:
        raise ValueError("at least three point pairs are needed")
    if not np.isfinite(a).all() or not np.isfinite(b).all():
        raise ValueError("point coordinates must be finite")
    return a, b


def umeyama(Xa, Xb, with_scale: bool = False) -> tuple[np.ndarray, np.ndarray, float]:
    """Least-squares ``Xb ~= s * R @ Xa + t``; returns ``(R, t, s)`` with ``s = 1`` unless asked.

    ``R`` is always a proper rotation (det = +1). Raises ``ValueError`` when the points do
    not determine a rotation (fewer than three, coincident or collinear).
    """
    a, b = _check_pairs(Xa, Xb)
    w = np.ones(len(a))
    w /= w.sum()
    centre_a, centre_b = w @ a, w @ b
    a, b = a - centre_a, b - centre_b
    for points in (a, b):
        sv = np.linalg.svd(points * np.sqrt(w[:, None]), compute_uv=False)
        if sv[0] == 0 or sv[1] <= sv[0] * 1e-12:
            raise ValueError("point geometry is coincident or collinear")
    U, sv, Vt = np.linalg.svd((b * w[:, None]).T @ a)
    if sv[0] == 0 or sv[1] <= sv[0] * 1e-12:
        raise ValueError("cross-covariance does not determine a unique rotation")
    signs = np.ones(3)
    signs[-1] = 1.0 if np.linalg.det(U @ Vt) > 0 else -1.0  # avoid a reflection
    R = (U * signs) @ Vt
    s = float(sv @ signs / np.sum(w[:, None] * a ** 2)) if with_scale else 1.0
    return R, centre_b - s * R @ centre_a, s


def _as_T(R: np.ndarray, t: np.ndarray) -> np.ndarray:
    T = np.eye(4)
    T[:3, :3], T[:3, 3] = R, t
    return T


def kabsch(Xa, Xb) -> np.ndarray:
    """Closed-form rigid fit on all points: ``T_ab`` (4,4) with ``Xb ~= T_ab @ Xa``."""
    R, t, _ = umeyama(Xa, Xb)
    return _as_T(R, t)


def residuals(T_ab: np.ndarray, Xa, Xb) -> np.ndarray:
    """Euclidean distance (metres) of each transformed ``Xa`` from its ``Xb``."""
    return np.linalg.norm(np.asarray(Xa) @ T_ab[:3, :3].T + T_ab[:3, 3] - np.asarray(Xb), axis=1)


def ransac_kabsch(Xa, Xb, thresh: float = 0.03, iters: int = 256, refit: bool = True,
                  seed: int = 0, min_inliers: int = 6) -> tuple[np.ndarray, np.ndarray, dict]:
    """RANSAC around Kabsch. Returns ``(T_ab, inlier_mask, info)``.

    Each iteration fits three distinct random pairs and counts the points within
    ``thresh`` metres; the hypothesis with the most inliers wins (ties: smaller sum of
    squared inlier residuals). With ``refit=True`` Kabsch is then re-fitted on the
    inliers and the inlier set recomputed, repeated until it stops changing (at most 20
    rounds). With ``refit=False`` the winning 3-point hypothesis and its inliers are
    returned as they are.

    ``info`` has ``n_hypotheses`` (non-degenerate samples with >= ``min_inliers``
    inliers) and ``refit_rounds``. The random generator is local and seeded, so the
    result is deterministic. Raises ``RuntimeError`` when no hypothesis reaches
    ``min_inliers`` or the re-fit loses consensus, ``ValueError`` on bad input.
    """
    a, b = _check_pairs(Xa, Xb)
    if not np.isfinite(thresh) or thresh <= 0 or iters < 1 or min_inliers < 3:
        raise ValueError("need thresh > 0, iters >= 1 and min_inliers >= 3")
    if len(a) < min_inliers:
        raise ValueError("fewer point pairs than min_inliers")
    rng = np.random.default_rng(seed)
    # Explicit uniform p keeps the random stream identical to the runs that produced the
    # committed results; do not drop it as a "simplification".
    uniform = np.full(len(a), 1.0 / len(a))
    best_mask, best_score, best_fit, n_hypotheses = None, (-1, -np.inf), None, 0
    for _ in range(iters):
        sample = rng.choice(len(a), size=3, replace=False, p=uniform)
        try:
            R, t, _ = umeyama(a[sample], b[sample])
        except ValueError:  # degenerate triangle
            continue
        r = np.linalg.norm(a @ R.T + t - b, axis=1)
        mask = r <= thresh
        if mask.sum() < min_inliers:
            continue
        n_hypotheses += 1
        score = (int(mask.sum()), -float(np.sum(r[mask] ** 2)))
        if score > best_score:
            best_mask, best_score, best_fit = mask, score, (R, t)
    if best_mask is None:
        raise RuntimeError("RANSAC found no consensus")
    info = dict(n_hypotheses=n_hypotheses, refit_rounds=0)
    if not refit:
        return _as_T(*best_fit), best_mask, info

    # A 3-point hypothesis has high variance. Re-fit on all inliers and iterate until the
    # inlier set stops changing; the default results depend on this step.
    mask = best_mask
    for round_ in range(1, 21):
        try:
            R, t, _ = umeyama(a[mask], b[mask])
        except ValueError as exc:
            raise RuntimeError("RANSAC consensus is degenerate") from exc
        updated = np.linalg.norm(a @ R.T + t - b, axis=1) <= thresh
        if updated.sum() < min_inliers:
            raise RuntimeError("re-fitted RANSAC consensus has too few inliers")
        info["refit_rounds"] = round_
        if np.array_equal(updated, mask):
            return _as_T(R, t), updated, info
        mask = updated
    raise RuntimeError("RANSAC inlier re-fit did not converge")


def solve_pair(Xa, Xb, method: str = "ransac_kabsch", refit: bool = True, thresh: float = 0.03,
               iters: int = 256, min_inliers: int = 6, seed: int = 0
               ) -> tuple[np.ndarray, np.ndarray]:
    """One entry point for every solver variant: returns ``(T_ab, inlier_mask)``.

    ``method="kabsch"`` is the plain closed form (every point counts as an inlier, the
    RANSAC arguments are ignored); ``method="ransac_kabsch"`` with ``refit`` True/False
    are the robust variants. Raises ``ValueError`` / ``RuntimeError`` when a pair cannot
    be solved.
    """
    if method == "kabsch":
        return kabsch(Xa, Xb), np.ones(len(Xa), dtype=bool)
    if method == "ransac_kabsch":
        T, inliers, _ = ransac_kabsch(Xa, Xb, thresh=thresh, iters=iters, refit=refit,
                                      seed=seed, min_inliers=min_inliers)
        return T, inliers
    raise ValueError(f"solver method must be one of {SOLVER_METHODS}, got {method!r}")
