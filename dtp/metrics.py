"""Trajectory evaluation: alignment, absolute trajectory error, relative pose error, drift.

An estimated trajectory lives in its own world frame (the first camera), and a
pseudo-ground-truth trajectory has its own frame and, for most models, its own scale.
So before comparing we *align*: find the rigid (SE3) or similarity (Sim3 = rigid +
one scale) transform of the estimated camera centres that best matches the reference
centres, and apply it to the whole estimate.

* **ATE** (absolute trajectory error): RMSE of the distance between aligned and
  reference camera centres. One number for global consistency.
* **RPE** (relative pose error): compare the motion between two frames ``delta`` apart
  in the estimate and in the reference; RMSE of the translation and rotation
  differences. Local accuracy, insensitive to where the trajectory has drifted to.
* **Drift**: align on the first frames only and watch the error grow; the final error
  as a percentage of the path length is the drift rate.

All functions take camera-to-world poses (N,4,4) for the *same* frames in the same
order; use ``match_frames`` first when the reference only has some of the frames
(pseudo-GT is computed on roughly every 10th frame). Distances are metres unless a
name says ``_cm``. Errors are measured in the reference frame; ``evaluate_trajectory``
explains how a reference with arbitrary scale is given a metric unit.
"""
from __future__ import annotations

import numpy as np
from scipy.spatial.transform import Rotation

from .solvers import umeyama

ALIGN_MODES = ("se3", "sim3")


def match_frames(frames_est: np.ndarray, frames_ref: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """Positions ``(i_est, i_ref)`` of the frame indices both trajectories contain, in order."""
    common, i_est, i_ref = np.intersect1d(frames_est, frames_ref, return_indices=True)
    return i_est, i_ref


def _check(T_est, T_ref) -> tuple[np.ndarray, np.ndarray]:
    est, ref = np.asarray(T_est, dtype=np.float64), np.asarray(T_ref, dtype=np.float64)
    if est.ndim != 3 or est.shape[1:] != (4, 4) or est.shape != ref.shape or len(est) == 0:
        raise ValueError("trajectories must have matching, non-empty shape (N, 4, 4)")
    if not np.isfinite(est).all() or not np.isfinite(ref).all():
        raise ValueError("trajectories must be finite")
    return est, ref


def _align_degenerate(est: np.ndarray, ref: np.ndarray, with_scale: bool):
    """Alignment when the centres do not fix a rotation (fewer than 3, or on a line).

    The first orientations give the rotation; a remaining rotation about the line of
    motion is chosen to bring the motion directions together.
    """
    a, b = est[:, :3, 3], ref[:, :3, 3]
    ca, cb = a.mean(axis=0), b.mean(axis=0)
    a, b = a - ca, b - cb
    R = ref[0, :3, :3] @ est[0, :3, :3].T
    U, sv, Vt = np.linalg.svd(b.T @ (a @ R.T))
    if sv[0] > 0:
        fix, _ = Rotation.align_vectors(U[:, 0][None], Vt[0][None])
        R = fix.as_matrix() @ R
    s = 1.0
    spread = np.sum(a ** 2)
    if with_scale and spread > 0:
        s = float(np.sum(b * (a @ R.T)) / spread)
        if s <= 0:
            raise ValueError("camera centres do not determine a positive scale")
    return R, cb - s * R @ ca, s


def align(T_est, T_ref, mode: str = "sim3") -> tuple[np.ndarray, float]:
    """Align ``T_est`` to ``T_ref`` on the camera centres; returns ``(T_aligned, scale)``.

    ``mode="se3"``: rotation + translation (scale 1), for references in metres.
    ``mode="sim3"``: also one scale factor, for references with arbitrary scale.
    The world rotation is applied to every orientation and the similarity to every
    centre; rotation blocks stay pure rotations. Inputs are not modified.
    """
    est, ref = _check(T_est, T_ref)
    if mode not in ALIGN_MODES:
        raise ValueError(f"mode must be one of {ALIGN_MODES}, got {mode!r}")
    # The scale is fitted on the camera centres only; the rotation blocks stay pure
    # rotations (Sim3 here is rigid + one scale, not a general 4x4 similarity).
    a, b = est[:, :3, 3], ref[:, :3, 3]
    sv = np.linalg.svd((b - b.mean(axis=0)).T @ (a - a.mean(axis=0)), compute_uv=False)
    if len(est) < 3 or sv[0] == 0 or sv[1] <= sv[0] * 1e-12:
        R, t, s = _align_degenerate(est, ref, mode == "sim3")
    else:
        R, t, s = umeyama(a, b, with_scale=mode == "sim3")
    aligned = est.copy()
    aligned[:, :3, :3] = R @ est[:, :3, :3]
    aligned[:, :3, 3] = s * (a @ R.T) + t
    return aligned, s


def ate_rmse(T_est, T_ref, mode: str = "sim3") -> float:
    """Absolute trajectory error: RMSE of camera centres after alignment, in the
    reference's units (metres for a metric reference)."""
    aligned, _ = align(T_est, T_ref, mode)
    diff = aligned[:, :3, 3] - np.asarray(T_ref)[:, :3, 3]
    return float(np.sqrt(np.mean(np.sum(diff ** 2, axis=1))))


def _relative(T: np.ndarray, i: np.ndarray, j: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """Rotation and translation of ``inv(T[j]) @ T[i]`` for index arrays i, j."""
    Rj_T = T[j, :3, :3].transpose(0, 2, 1)
    return Rj_T @ T[i, :3, :3], np.einsum("nij,nj->ni", Rj_T, T[i, :3, 3] - T[j, :3, 3])


def _angle_deg(Ra: np.ndarray, Rb: np.ndarray) -> np.ndarray:
    return np.rad2deg(Rotation.from_matrix(Ra.transpose(0, 2, 1) @ Rb).magnitude())


def rpe(T_est, T_ref, delta: int = 1) -> dict:
    """Relative pose error between array positions ``i`` and ``i + delta``. No alignment here.

    The motion from one pose to the other is computed in both trajectories and compared.
    ``delta`` counts positions, so for a sampled reference it counts samples, not video
    frames. Pass an aligned estimate when the reference has a different scale.

    Returns ``n_pairs``, ``trans_rmse`` / ``trans_mean`` / ``trans_median`` (metres) and
    ``rot_rmse_deg`` / ``rot_mean_deg`` / ``rot_median_deg``. ``delta`` must be in
    ``[1, N - 1]``.
    """
    est, ref = _check(T_est, T_ref)
    if not 1 <= delta < len(est):
        raise ValueError("delta must be an integer in [1, N-1]")
    i = np.arange(len(est) - int(delta))
    j = i + int(delta)
    R_est, t_est = _relative(est, i, j)
    R_ref, t_ref = _relative(ref, i, j)
    trans = np.linalg.norm(t_est - t_ref, axis=1)
    rot = _angle_deg(R_ref, R_est)
    return dict(n_pairs=int(len(i)),
                trans_rmse=float(np.sqrt(np.mean(trans ** 2))),
                rot_rmse_deg=float(np.sqrt(np.mean(rot ** 2))),
                trans_mean=float(trans.mean()), rot_mean_deg=float(rot.mean()),
                trans_median=float(np.median(trans)), rot_median_deg=float(np.median(rot)))


def path_length(T_wc) -> float:
    """Length (metres) of the polyline through the camera centres."""
    centres = np.asarray(T_wc)[:, :3, 3]
    return float(np.linalg.norm(np.diff(centres, axis=0), axis=1).sum())


def align_on_prefix(T_est, T_ref, k: int, scale: float = 1.0) -> np.ndarray:
    """Align on the first ``k`` frames only and apply that to all frames.

    The rotation is the average of ``R_ref @ R_est^T`` over the prefix (orientations pin
    it down even when the first frames barely move), the translation matches the prefix
    centroids, and ``scale`` is given by the caller (1 for a metric reference, the
    whole-trajectory Sim3 scale otherwise: a few early frames cannot fix a scale).
    """
    est, ref = _check(T_est, T_ref)
    k = int(min(max(k, 1), len(est)))
    U, _, Vt = np.linalg.svd(np.einsum("nij,nkj->ik", ref[:k, :3, :3], est[:k, :3, :3]))
    R = U @ np.diag([1.0, 1.0, np.sign(np.linalg.det(U @ Vt))]) @ Vt
    t = ref[:k, :3, 3].mean(axis=0) - scale * R @ est[:k, :3, 3].mean(axis=0)
    out = est.copy()
    out[:, :3, :3] = R @ est[:, :3, :3]
    out[:, :3, 3] = scale * est[:, :3, 3] @ R.T + t
    return out


def drift(T_est, T_ref, k: int, scale: float = 1.0, metric_scale: float = 1.0) -> dict:
    """Error growth after aligning on the first ``k`` frames only.

    ``scale`` converts the estimate's units to the reference's (see ``align_on_prefix``).
    The comparison is made in the reference frame; every length is multiplied by
    ``metric_scale``, the factor that turns the reference's units into metres (1 for a
    metric reference, see ``evaluate_trajectory``).

    Returns per-frame curves ``path_m`` (reference path length so far), ``trans_err_cm``
    and ``rot_err_deg``, and the end-point summary: ``final_trans_cm``, ``final_rot_deg``,
    ``max_trans_cm``, ``path_length_m`` and ``final_trans_pct`` = final translation error
    as a percentage of the reference path length (unit-free; None for a stationary
    reference).
    """
    aligned = align_on_prefix(T_est, T_ref, k, scale)
    ref = np.asarray(T_ref, dtype=np.float64)
    trans = 100.0 * metric_scale * np.linalg.norm(aligned[:, :3, 3] - ref[:, :3, 3], axis=1)
    rot = _angle_deg(ref[:, :3, :3], aligned[:, :3, :3])
    steps = metric_scale * np.linalg.norm(np.diff(ref[:, :3, 3], axis=0), axis=1)
    path = np.concatenate([[0.0], np.cumsum(steps)])
    length = float(path[-1])
    return dict(path_m=path, trans_err_cm=trans, rot_err_deg=rot,
                final_trans_cm=float(trans[-1]), final_rot_deg=float(rot[-1]),
                max_trans_cm=float(trans.max()), path_length_m=length,
                # centimetres per metre of path is already a percentage
                final_trans_pct=float(trans[-1] / length) if length > 0 else None)


def reference_metric_scale(T_ref, frames_ref, T_metric, frames_metric) -> float | None:
    """Factor that turns lengths in a reference's frame into metres.

    It is the scale of the Sim3 alignment of the reference onto a metric trajectory of
    the same camera (here: the phone's ARKit poses) on their common frames. None when
    they share fewer than three frames.
    """
    i_ref, i_metric = match_frames(frames_ref, frames_metric)
    if len(i_ref) < 3:
        return None
    return float(align(np.asarray(T_ref)[i_ref], np.asarray(T_metric)[i_metric], "sim3")[1])


def evaluate_trajectory(T_est, frames_est, T_ref, frames_ref, mode: str = "sim3",
                        fps: float = 30.0, metric_scale: float = 1.0,
                        translation_units: str = "metres") -> dict:
    """Everything reported for one (estimate, reference, alignment) combination.

    Matches the two trajectories on their common frame indices and aligns the estimate
    *onto* the reference with ``mode`` (the proposal's protocol: "align our trajectory to
    the pseudo-GT"). Errors are measured in the reference frame.

    **Units.** A pseudo-GT such as Pi3X or VGGT has an arbitrary scale, so a length in
    its frame is not in metres. ``metric_scale`` is the factor that makes it metric; all
    translation errors (ATE, RPE translation, drift lengths) are multiplied by it. It is
    a property of the *reference* (see ``reference_metric_scale`` and
    ``dtp.pipeline.set_metric_scales``: the Sim3 scale that maps the reference onto the
    phone's metric ARKit poses), computed once per segment and never from the estimate,
    so every estimate scored against the same reference is multiplied by the same
    constant. In particular an estimate of the wrong size is not rewarded: Sim3 rescales
    it onto the reference and its shape error is measured in the same centimetres as
    everyone else's. For a metric reference (ARKit, MapAnything) the factor is 1.

    What this means: a non-metric pseudo-GT supplies the *shape* of the reference
    trajectory, and its unit is fixed with the phone's poses. The centimetre values are
    therefore independent of ARKit in shape but not in scale. When the reference itself
    is broken, the factor is as meaningless as the reference. Without any metric poses
    pass ``metric_scale=1`` and ``translation_units="reference (non-metric)"``.

    Returns (JSON-serialisable): ``alignment``, ``n_frames``, ``scale`` (the fitted
    scale estimate -> reference; 1 for SE3; far from the value other runs get = this
    estimate has the wrong size), ``metric_scale``, ``translation_units``,
    ``ate_rmse_cm``, ``rpe_step`` and ``rpe_1s`` (RPE of the aligned estimate over one
    sample of the matched trajectory and over the number of samples closest to one
    second; each has ``delta_samples``, ``delta_frames`` (median frame gap of those
    pairs), ``n_pairs``, ``trans_rmse_cm``, ``rot_rmse_deg``; None when the trajectory is
    too short), and ``drift`` (alignment on the first second only: ``final_trans_cm``,
    ``final_rot_deg``, ``final_trans_pct``, ``max_trans_cm``, ``path_length_m``).
    Rotation errors and the drift percentage are unit-free.
    """
    i_est, i_ref = match_frames(frames_est, frames_ref)
    if len(i_est) < 2:
        raise ValueError("fewer than two common frames between estimate and reference")
    est, ref = np.asarray(T_est)[i_est], np.asarray(T_ref)[i_ref]
    frames = np.asarray(frames_est)[i_est]
    aligned, scale = align(est, ref, mode)
    to_cm = 100.0 * metric_scale            # reference-frame length -> centimetres
    diff = aligned[:, :3, 3] - ref[:, :3, 3]
    spacing = float(np.median(np.diff(frames)))
    samples_per_second = max(1, int(round(fps / spacing)))

    def rpe_at(delta: int) -> dict | None:
        if delta >= len(frames):
            return None
        r = rpe(aligned, ref, delta)
        return dict(delta_samples=int(delta),
                    delta_frames=float(np.median(frames[delta:] - frames[:-delta])),
                    n_pairs=r["n_pairs"], trans_rmse_cm=to_cm * r["trans_rmse"],
                    rot_rmse_deg=r["rot_rmse_deg"])

    prefix = int(max(2, np.sum(frames - frames[0] <= fps)))
    d = drift(est, ref, prefix, scale, metric_scale)
    return dict(alignment=mode, n_frames=int(len(frames)), scale=float(scale),
                metric_scale=float(metric_scale), translation_units=translation_units,
                ate_rmse_cm=to_cm * float(np.sqrt(np.mean(np.sum(diff ** 2, axis=1)))),
                rpe_step=rpe_at(1), rpe_1s=rpe_at(samples_per_second),
                drift={key: d[key] for key in ("final_trans_cm", "final_rot_deg",
                                               "final_trans_pct", "max_trans_cm", "path_length_m")})
