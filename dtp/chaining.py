"""Chaining pairwise poses into a trajectory (design question c).

Every frame b > 0 is attached to one earlier frame a by solving the relative pose
``T_ab`` from the points valid in both, and then ``T_wc[b] = T_wc[a] @ inv(T_ab)``.
The first camera is the world frame (``T_wc[0] = I``). The two modes differ only in
which frame a is used:

* ``consecutive``: ``a = b - 1`` (``b - step`` in general). Every pair has many shared
  points and little motion, but each of the N-1 small errors is accumulated.
* ``keyframe``: every ``kf_step``-th frame is a keyframe; a frame attaches to the latest
  keyframe before it (``a = ((b - 1) // kf_step) * kf_step``), so keyframes chain to
  each other and the frames in between hang off one keyframe. An error is accumulated
  only once per keyframe, at the price of fewer shared points over the longer gap.

When a pair cannot be solved (fewer shared points than ``max(3, min_inliers)``, or the
solver finds no consensus) the frame is not dropped: its pose is predicted by repeating
the motion of the previous two frames (constant velocity), or by holding the previous
pose when only one exists, and the pair is flagged ``failed``.
"""
from __future__ import annotations

import numpy as np
from scipy.spatial.transform import Rotation

from .solvers import residuals, solve_pair

CHAIN_MODES = ("consecutive", "keyframe")


def pair_list(n_frames: int, mode: str = "keyframe", kf_step: int = 5, step: int = 1
              ) -> list[tuple[int, int]]:
    """The (a, b) frame pairs solved for a sequence of ``n_frames``, one per frame b >= 1."""
    if mode not in CHAIN_MODES:
        raise ValueError(f"chaining mode must be one of {CHAIN_MODES}, got {mode!r}")
    if kf_step < 1 or step < 1:
        raise ValueError("kf_step and step must be >= 1")
    if mode == "consecutive":
        return [(max(0, b - step), b) for b in range(1, n_frames)]
    return [(((b - 1) // kf_step) * kf_step, b) for b in range(1, n_frames)]


def solve_frame_pair(X: np.ndarray, valid: np.ndarray, a: int, b: int,
                     solver: dict | None = None) -> tuple[np.ndarray | None, dict]:
    """Solve ``T_ab`` from the points valid in both frames; returns ``(T_ab, record)``.

    ``solver`` holds keyword arguments of ``dtp.solvers.solve_pair``. ``T_ab`` is None
    when the pair fails. The record (JSON-serialisable) has ``a``, ``b``, ``n_points``
    (shared points), ``inlier_count``, ``inlier_ratio``, ``residual_median`` (metres,
    over inliers), ``failed`` and ``failure_reason``.
    """
    solver = dict(solver or {})
    shared = valid[a] & valid[b] & np.isfinite(X[a]).all(axis=1) & np.isfinite(X[b]).all(axis=1)
    count = int(shared.sum())
    record = dict(a=int(a), b=int(b), n_points=count, inlier_count=0, inlier_ratio=0.0,
                  residual_median=None, failed=True, failure_reason=None)
    if count < max(3, solver.get("min_inliers", 6)):
        record["failure_reason"] = "too_few_points"
        return None, record
    Xa, Xb = X[a, shared], X[b, shared]
    try:
        T_ab, inliers = solve_pair(Xa, Xb, **solver)
    except (ValueError, RuntimeError, np.linalg.LinAlgError) as exc:
        record["failure_reason"] = str(exc)
        return None, record
    record.update(inlier_count=int(inliers.sum()), inlier_ratio=float(inliers.mean()),
                  residual_median=float(np.median(residuals(T_ab, Xa, Xb)[inliers])),
                  failed=False)
    return T_ab, record


def predict_pose(T_wc: np.ndarray, timestamps: np.ndarray, b: int) -> tuple[np.ndarray, str]:
    """Pose guess for frame b from the frames before it: constant velocity, or hold."""
    guess = T_wc[b - 1].copy()
    if b < 2:
        return guess, "hold"
    ratio = (timestamps[b] - timestamps[b - 1]) / (timestamps[b - 1] - timestamps[b - 2])
    guess[:3, 3] += ratio * (T_wc[b - 1, :3, 3] - T_wc[b - 2, :3, 3])
    turn = T_wc[b - 2, :3, :3].T @ T_wc[b - 1, :3, :3]
    guess[:3, :3] = T_wc[b - 1, :3, :3] @ Rotation.from_rotvec(
        ratio * Rotation.from_matrix(turn).as_rotvec()).as_matrix()
    return guess, "constant_velocity"


def chain(X: np.ndarray, valid: np.ndarray, mode: str = "keyframe", kf_step: int = 5,
          step: int = 1, solver: dict | None = None, timestamps: np.ndarray | None = None
          ) -> tuple[np.ndarray, dict]:
    """Build a trajectory from lifted tracks. Returns ``(T_wc (N,4,4), info)``.

    ``X`` (N,P,3) are camera-frame points and ``valid`` (N,P) says which may be used
    (see ``dtp.geometry.lift_tracks`` and ``dtp.filters.combine``). ``solver`` holds
    ``dtp.solvers.solve_pair`` keyword arguments (default: RANSAC-Kabsch with re-fit).
    ``timestamps`` (N,) are only used to predict the pose of a failed frame; frame
    numbers are used when omitted.

    ``info["pairs"]`` has one record per frame b >= 1 (see ``solve_frame_pair``, plus
    ``fallback``: None, ``"constant_velocity"`` or ``"hold"``); ``failed_frames``,
    ``n_failed_pairs``, ``failed_pair_fraction``, ``median_inliers`` and
    ``valid_per_frame`` summarise them.
    """
    X, valid = np.asarray(X, dtype=np.float64), np.asarray(valid, dtype=bool)
    if X.ndim != 3 or X.shape[2] != 3 or valid.shape != X.shape[:2]:
        raise ValueError("expected X (N,P,3) and valid (N,P)")
    n = len(X)
    times = np.arange(n, dtype=np.float64) if timestamps is None else np.asarray(timestamps, float)
    if len(times) != n or np.any(np.diff(times) <= 0):
        raise ValueError("timestamps must be strictly increasing, one per frame")
    T_wc = np.repeat(np.eye(4)[None], n, axis=0)
    records = []
    for a, b in pair_list(n, mode, kf_step, step):
        T_ab, record = solve_frame_pair(X, valid, a, b, solver)
        if T_ab is None:
            T_wc[b], record["fallback"] = predict_pose(T_wc, times, b)
        else:
            # T_ab maps frame-a points into frame b. Invert it to move the camera pose
            # from the anchor frame a to frame b in the world frame.
            T_wc[b] = T_wc[a] @ np.linalg.inv(T_ab)
            record["fallback"] = None
        records.append(record)
    failed = [r["b"] for r in records if r["failed"]]
    info = dict(mode=mode, kf_step=int(kf_step), step=int(step), pairs=records,
                failed_frames=failed, n_failed_pairs=len(failed),
                failed_pair_fraction=len(failed) / len(records) if records else 0.0,
                median_inliers=float(np.median([r["inlier_count"] for r in records])) if records else 0.0,
                valid_per_frame=valid.sum(axis=1).tolist())
    return T_wc, info
