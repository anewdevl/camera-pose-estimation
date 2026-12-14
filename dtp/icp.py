"""ICP refinement of solved poses on the dense LiDAR depth (optional proposal item).

The first solve uses a few hundred tracked points per frame pair. The depth maps hold
tens of thousands of points each, so after the solve every pair ``(a, b)`` can be
refined by sliding depth map a onto depth map b, starting from the solved ``T_ab``.

**Point-to-plane, not point-to-point.** Two depth maps of the same surface never sample
the same surface points, so matching "nearest points" and pulling them together
(point-to-point) drags the pose along the surface towards the sampling pattern. The
point-to-plane error only measures the distance of a point from the *tangent plane* of
its match, which is zero wherever the point lies on the surface, so it converges faster
and is not biased by sampling. Its price: a direction in which the scene looks the same
(sliding along a single wall or a table top) is not constrained at all.

One refinement (``icp_pair``):

1. back-project both depth maps to points; compute a normal for each pixel from its four
   neighbours (no normal next to a hole or a depth discontinuity);
2. move the points of frame a with the current ``T_ab`` and project them into image b;
   the match of a point is the pixel it lands on (*projective association*: no search
   structure is needed because the target is a depth image);
3. keep matches that are closer than ``max_corr_m`` and whose normals agree;
4. solve the small-motion least-squares problem ``sum ((R x + t - y) . n)^2`` (a 6x6
   linear system) and apply the update; repeat until the update is negligible.

Guards (``ICPGuard``, used by ``refine_pair``), because an ICP that silently makes a
pose worse is worse than no ICP:

* a motion direction is only updated when the matches constrain it (eigenvalue of the
  6x6 system above ``min_eig_ratio`` of the largest), so a lone plane cannot make the
  pose slide;
* the refined pose is kept only if enough of the cloud is matched (``min_overlap``),
  the overlap did not shrink, the point-to-plane error did not grow, and the pose moved
  less than ``max_dt_m`` / ``max_dr_deg`` from the solved one. Otherwise the solved pose
  is kept unchanged.

All parameter values below were fixed before any ICP result was looked at and are used
unchanged on every capture. No reference trajectory is used anywhere in this module.
"""
from __future__ import annotations

import time
from dataclasses import asdict, dataclass

import numpy as np
from scipy.spatial.transform import Rotation

from .chaining import predict_pose


@dataclass(frozen=True)
class ICPParams:
    stride: int = 2               # use every stride-th pixel of the source depth map
    max_corr_m: float = 0.05      # a match farther than this is dropped
    max_normal_deg: float = 30.0  # ... and so is one whose two normals differ by more
    edge_rel: float = 0.05        # no normal where a neighbour's depth differs by > 5 %
    max_iter: int = 20
    tol_m: float = 1e-5           # stop when an update is smaller than this ...
    tol_deg: float = 1e-3         # ... and this
    min_eig_ratio: float = 0.01   # motion directions weaker than this are not updated
    min_conf: int = 2             # LiDAR confidence needed (ignored without a map)
    max_depth_m: float = 4.5
    min_pairs: int = 500          # fewer matches than this: no refinement


@dataclass(frozen=True)
class ICPGuard:
    min_overlap: float = 0.30       # matched share of the source points after refinement
    max_overlap_drop: float = 0.02  # overlap after >= overlap before - this
    max_rmse_ratio: float = 1.05    # point-to-plane RMSE after <= 1.05 x before
    max_dt_m: float = 0.05          # largest accepted translation change of T_ab
    max_dr_deg: float = 2.0         # largest accepted rotation change of T_ab


@dataclass
class DepthCloud:
    """One depth map as an organised point cloud (arrays shaped like the image)."""

    points: np.ndarray    # (h,w,3) camera-frame points, NaN where invalid
    normals: np.ndarray   # (h,w,3) unit normals facing the camera, NaN where undefined
    valid: np.ndarray     # (h,w) bool: point and normal are both defined
    K: np.ndarray         # (3,3) intrinsics of the depth map


def depth_cloud(depth: np.ndarray, K: np.ndarray, conf: np.ndarray | None = None,
                params: ICPParams = ICPParams()) -> DepthCloud:
    """Back-project a depth map (h,w) and estimate a normal at every pixel.

    The normal is the cross product of the horizontal and vertical central differences
    of the point map. It is undefined when the pixel or one of its four neighbours is
    invalid (0, beyond ``max_depth_m``, low confidence) or when a neighbour's depth
    differs from the pixel's by more than ``edge_rel`` (a depth discontinuity).
    """
    z = np.asarray(depth, dtype=np.float64)
    h, w = z.shape
    good = np.isfinite(z) & (z > 0) & (z < params.max_depth_m)
    if conf is not None:
        good &= np.asarray(conf) >= params.min_conf
    v, u = np.mgrid[0:h, 0:w]
    rays = np.stack([(u - K[0, 2]) / K[0, 0], (v - K[1, 2]) / K[1, 1], np.ones((h, w))], axis=-1)
    points = rays * np.where(good, z, np.nan)[..., None]

    normals = np.full((h, w, 3), np.nan)
    valid = np.zeros((h, w), bool)
    centre = z[1:-1, 1:-1]
    left, right, up, down = z[1:-1, :-2], z[1:-1, 2:], z[:-2, 1:-1], z[2:, 1:-1]
    smooth = (good[1:-1, 1:-1] & good[1:-1, :-2] & good[1:-1, 2:] & good[:-2, 1:-1] & good[2:, 1:-1])
    for neighbour in (left, right, up, down):
        smooth &= np.abs(neighbour - centre) < params.edge_rel * centre
    with np.errstate(invalid="ignore"):
        n = np.cross(points[1:-1, 2:] - points[1:-1, :-2], points[2:, 1:-1] - points[:-2, 1:-1])
        length = np.linalg.norm(n, axis=-1)
        smooth &= length > 0
        n = n / length[..., None]
        n = np.where(np.sum(n * points[1:-1, 1:-1], axis=-1, keepdims=True) > 0, -n, n)
    normals[1:-1, 1:-1][smooth] = n[smooth]
    valid[1:-1, 1:-1] = smooth
    return DepthCloud(points, normals, valid, np.asarray(K, dtype=np.float64))


def _source(cloud: DepthCloud, stride: int) -> tuple[np.ndarray, np.ndarray]:
    keep = np.zeros_like(cloud.valid)
    keep[::stride, ::stride] = cloud.valid[::stride, ::stride]
    return cloud.points[keep], cloud.normals[keep]


def _match(P: np.ndarray, Np: np.ndarray, target: DepthCloud, T: np.ndarray, params: ICPParams
           ) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Projective association of source points ``P`` (with normals ``Np``) under ``T``.

    Returns the moved source points ``Q`` (M,3) that found a match, the matched target
    normals ``n`` (M,3) and the signed point-to-plane distances ``r`` (M,).
    """
    Q = P @ T[:3, :3].T + T[:3, 3]
    K, (h, w) = target.K, target.valid.shape
    with np.errstate(divide="ignore", invalid="ignore"):
        u = np.rint(K[0, 0] * Q[:, 0] / Q[:, 2] + K[0, 2])
        v = np.rint(K[1, 1] * Q[:, 1] / Q[:, 2] + K[1, 2])
    inside = (Q[:, 2] > 0) & (u >= 0) & (u < w) & (v >= 0) & (v < h)
    idx = np.flatnonzero(inside)
    ui, vi = u[idx].astype(int), v[idx].astype(int)
    idx, ui, vi = (x[target.valid[vi, ui]] for x in (idx, ui, vi))
    diff = Q[idx] - target.points[vi, ui]
    n = target.normals[vi, ui]
    turned = Np[idx] @ T[:3, :3].T
    keep = ((np.linalg.norm(diff, axis=1) < params.max_corr_m)
            & (np.sum(turned * n, axis=1) > np.cos(np.deg2rad(params.max_normal_deg))))
    return Q[idx][keep], n[keep], np.sum(diff[keep] * n[keep], axis=1)


def _step(Q: np.ndarray, n: np.ndarray, r: np.ndarray, min_eig_ratio: float) -> np.ndarray:
    """One Gauss-Newton update (4x4) for the point-to-plane error, small-angle form.

    A small motion ``(w, v)`` changes the residual by ``(Q x n) . w + n . v``. The
    rotation columns are divided by the mean point distance so that both halves of the
    6x6 system are in the same units, and directions whose eigenvalue is below
    ``min_eig_ratio`` of the largest are left untouched.
    """
    size = float(np.mean(np.linalg.norm(Q, axis=1)))
    J = np.concatenate([np.cross(Q, n) / size, n], axis=1)
    eigval, eigvec = np.linalg.eigh(J.T @ J)
    strong = eigval > min_eig_ratio * eigval[-1]
    x = eigvec[:, strong] @ ((eigvec[:, strong].T @ (-J.T @ r)) / eigval[strong])
    step = np.eye(4)
    step[:3, :3] = Rotation.from_rotvec(x[:3] / size).as_matrix()
    step[:3, 3] = x[3:]
    return step


def pose_change(T0: np.ndarray, T1: np.ndarray) -> tuple[float, float]:
    """(translation change in metres, rotation change in degrees) between two transforms."""
    turn = Rotation.from_matrix(T0[:3, :3].T @ T1[:3, :3]).magnitude()
    return float(np.linalg.norm(T1[:3, 3] - T0[:3, 3])), float(np.rad2deg(turn))


def icp_pair(source: DepthCloud, target: DepthCloud, T_init: np.ndarray,
             params: ICPParams = ICPParams()) -> tuple[np.ndarray, dict]:
    """Point-to-plane ICP of ``source`` (frame a) onto ``target`` (frame b) from ``T_init``.

    Returns ``(T_ab, stats)`` with no guard applied. ``stats``: ``n_source``,
    ``overlap0`` / ``overlap1`` (matched share of the source points before / after),
    ``rmse0`` / ``rmse1`` (point-to-plane RMSE in metres over the matches before / after),
    ``iterations``, ``converged``. With fewer than ``min_pairs`` matches at the start
    ``T_init`` is returned and ``stats["too_few"]`` is True.
    """
    P, Np = _source(source, params.stride)
    T = np.array(T_init, dtype=np.float64)
    Q, n, r = _match(P, Np, target, T, params)
    stats = dict(n_source=int(len(P)), overlap0=len(r) / max(len(P), 1),
                 rmse0=float(np.sqrt(np.mean(r ** 2))) if len(r) else None,
                 iterations=0, converged=False, too_few=len(r) < params.min_pairs)
    stats.update(overlap1=stats["overlap0"], rmse1=stats["rmse0"])
    if stats["too_few"]:
        return T, stats
    for it in range(1, params.max_iter + 1):
        step = _step(Q, n, r, params.min_eig_ratio)
        T = step @ T
        stats["iterations"] = it
        Q, n, r = _match(P, Np, target, T, params)
        dt, dr = pose_change(np.eye(4), step)
        if len(r) < params.min_pairs or (dt < params.tol_m and dr < params.tol_deg):
            stats["converged"] = len(r) >= params.min_pairs
            break
    stats.update(overlap1=len(r) / len(P), rmse1=float(np.sqrt(np.mean(r ** 2))) if len(r) else None)
    return T, stats


def refine_pair(source: DepthCloud, target: DepthCloud, T_init: np.ndarray,
                params: ICPParams = ICPParams(), guard: ICPGuard = ICPGuard()
                ) -> tuple[np.ndarray, dict]:
    """Guarded ICP: the refined ``T_ab`` if it passes every check, else ``T_init`` itself.

    The record has ``accepted``, ``reason`` (None, or why it was rejected:
    ``non_finite_init``, ``too_few_matches``, ``non_finite_icp``, ``low_overlap``,
    ``overlap_drop``, ``rmse_rise``, ``pose_jump``), the ``icp_pair`` statistics and
    ``dt_m`` / ``dr_deg``, the change ICP proposed (whether or not it was accepted).
    """
    record = dict(accepted=False, reason=None)
    if not np.isfinite(T_init).all():
        record["reason"] = "non_finite_init"
        return T_init, record
    T, stats = icp_pair(source, target, T_init, params)
    record.update(stats)
    if stats["too_few"]:
        record["reason"] = "too_few_matches"
        return T_init, record
    if not np.isfinite(T).all() or stats["rmse1"] is None:
        record["reason"] = "non_finite_icp"
        return T_init, record
    record["dt_m"], record["dr_deg"] = pose_change(T_init, T)
    if stats["overlap1"] < guard.min_overlap:
        record["reason"] = "low_overlap"
    elif stats["overlap1"] < stats["overlap0"] - guard.max_overlap_drop:
        record["reason"] = "overlap_drop"
    elif stats["rmse1"] > guard.max_rmse_ratio * stats["rmse0"]:
        record["reason"] = "rmse_rise"
    elif record["dt_m"] > guard.max_dt_m or record["dr_deg"] > guard.max_dr_deg:
        record["reason"] = "pose_jump"
    else:
        record["accepted"] = True
        return T, record
    return T_init, record


def refine_trajectory(depth: np.ndarray, K_depth: np.ndarray, conf: np.ndarray | None,
                      T_wc: np.ndarray, pairs: list[dict], timestamps: np.ndarray,
                      params: ICPParams = ICPParams(), guard: ICPGuard = ICPGuard()
                      ) -> tuple[np.ndarray, dict]:
    """Refine every solved pair of a trajectory with guarded ICP and chain again.

    ``T_wc`` (N,4,4) and ``pairs`` (records with ``a``, ``b``, ``failed``) come from
    ``dtp.chaining.chain``; the pairs are refined in the same order and chained the same
    way, so only the relative poses change. The start of each refinement is the solved
    ``T_ab = inv(T_wc[b]) @ T_wc[a]``. A rejected pair keeps that pose, so a run in which
    everything is rejected returns the input trajectory (up to rounding). A pair the
    first solve failed on starts from its constant-velocity guess and, if ICP is
    rejected too, is predicted again from the refined poses.

    ``info``: ``pairs`` (one ``refine_pair`` record each, plus ``a``, ``b``,
    ``solver_failed``), ``n_pairs``, ``n_accepted``, ``accept_rate``, ``reject_reasons``,
    the median / maximum accepted change, ``runtime_s`` and the parameters used.
    """
    T_wc = np.asarray(T_wc, dtype=np.float64)
    start = time.perf_counter()
    clouds: dict[int, DepthCloud] = {}

    def cloud(i: int) -> DepthCloud:
        if i not in clouds:
            clouds[i] = depth_cloud(depth[i], K_depth[i], None if conf is None else conf[i], params)
        return clouds[i]

    refined = T_wc.copy()
    records = []
    for pair in sorted(pairs, key=lambda p: p["b"]):
        a, b = int(pair["a"]), int(pair["b"])
        T_init = np.linalg.inv(T_wc[b]) @ T_wc[a]
        T_ab, record = refine_pair(cloud(a), cloud(b), T_init, params, guard)
        record.update(a=a, b=b, solver_failed=bool(pair.get("failed")))
        if not record["accepted"] and record["solver_failed"]:
            refined[b], _ = predict_pose(refined, timestamps, b)
        else:
            refined[b] = refined[a] @ np.linalg.inv(T_ab)
        records.append(record)
        for key in [k for k in clouds if k < a]:   # frames before the current anchor are done
            del clouds[key]
    accepted = [r for r in records if r["accepted"]]
    reasons: dict[str, int] = {}
    for r in records:
        if not r["accepted"]:
            reasons[r["reason"]] = reasons.get(r["reason"], 0) + 1

    def summary(key: str, scale: float, how) -> float | None:
        return float(scale * how([r[key] for r in accepted])) if accepted else None

    info = dict(params=asdict(params), guard=asdict(guard), pairs=records, n_pairs=len(records),
                n_accepted=len(accepted),
                accept_rate=len(accepted) / len(records) if records else 0.0,
                reject_reasons=reasons,
                median_dt_mm=summary("dt_m", 1000.0, np.median), max_dt_mm=summary("dt_m", 1000.0, np.max),
                median_dr_deg=summary("dr_deg", 1.0, np.median), max_dr_deg=summary("dr_deg", 1.0, np.max),
                runtime_s=time.perf_counter() - start)
    return refined, info
