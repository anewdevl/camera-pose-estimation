"""Failure diagnosis: is a bad pose caused by the point tracks, the depth maps, or both?

The pose solver sees only 3D points, and a 3D point is wrong when the tracked pixel is
wrong, when the depth read at it is wrong, or both. This module keeps the two apart
with three kinds of measurement, none of which needs ground truth:

1. **Track quality without depth.** Given a reference camera motion between two frames,
   a correct 2D correspondence must lie on its epipolar line. ``sampson_error`` is the
   distance (pixels) from that constraint; it never touches a depth map. Track survival
   (``track_survival``) says how many tracks there are to begin with.
2. **Depth quality without tracks.** ``warp_depth_error`` moves every pixel of one depth
   map into another frame with the reference motion and compares with the depth
   measured there; it never touches a track. ``depth_agreement`` compares two depth
   sources (LiDAR and PromptDA) at the same pixels, ``confidence_fractions`` summarises
   the LiDAR confidence map.
3. **Swap tests.** Replace one input and rerun the unchanged pipeline. The depth swap
   is the config key ``depth.source``. For the track swap there are two constructions
   of "tracks that are geometrically exact for the reference motion":
   ``reference_projected_tracks`` anchors every point once (at its query frame) and
   projects it into all frames; ``pair_swap_chain`` re-anchors at the first frame of
   every solved pair, which keeps exactly the point set of the original run.

``residual_split`` looks at the 3D residual the solver actually minimises and splits it
into the part along the viewing ray (what a depth error produces) and the part across
it (what a track error produces).

**The reference motion is not ground truth.** Everything here is measured relative to
ARKit (the phone's own visual-inertial odometry) or to a pseudo-GT model. An error in
the reference pose, rolling shutter, or a small time offset between the RGB frame and
the pose shows up in the epipolar and warp errors as if the tracks or the depth were
wrong. The measures are therefore upper bounds, most useful when compared between
segments, over time, or between two depth sources under the same reference.

Conventions as in the rest of the package: ``T_wc`` camera-to-world, ``T_ab`` maps
camera-a coordinates to camera-b coordinates, pixels are (u, v) = (column, row).
"""
from __future__ import annotations

import cv2
import numpy as np
from scipy.spatial.transform import Rotation
from scipy.stats import rankdata

from . import filters
from .chaining import pair_list, predict_pose, solve_frame_pair
from .geometry import (BAND_KERNEL, _neighbours, backproject_depth, inside_image, lift_tracks,
                       project)
from .tracks import Tracks

GROSS_PX = 7.5          # a "gross" epipolar error: 2 pixels at the tracker's 512-pixel input
MIN_BASELINE_M = 0.005  # below this the epipolar geometry of a pair is not defined well enough
AGE_BINS = ((0, 30), (30, 90), (90, 180), (180, None))   # track age in frames since the query


# ------------------------------------------------------------------ reference motion
def relative_pose(T_wc: np.ndarray, a: int, b: int) -> np.ndarray:
    """``T_ab`` (4,4): maps camera-a coordinates to camera-b coordinates."""
    return np.linalg.inv(T_wc[b]) @ T_wc[a]


def pose_error(T_est: np.ndarray, T_ref: np.ndarray, scale: float = 1.0) -> tuple[float, float]:
    """Difference of two relative poses: (translation error in metres, rotation error in degrees).

    ``scale`` multiplies the reference translation (for a reference that is not metric).
    """
    dt = float(np.linalg.norm(T_est[:3, 3] - scale * T_ref[:3, 3]))
    dR = Rotation.from_matrix(T_ref[:3, :3].T @ T_est[:3, :3]).magnitude()
    return dt, float(np.rad2deg(dR))


def motion_magnitude(T_ab: np.ndarray) -> tuple[float, float]:
    """(translation in metres, rotation in degrees) of a relative pose."""
    return (float(np.linalg.norm(T_ab[:3, 3])),
            float(np.rad2deg(Rotation.from_matrix(T_ab[:3, :3]).magnitude())))


# ------------------------------------------------------------------ tracks, no depth
def fundamental_matrix(T_ab: np.ndarray, K_a: np.ndarray, K_b: np.ndarray) -> np.ndarray:
    """F (3,3) with ``x_b^T F x_a = 0`` for pixels of the same static point.

    Built from the relative pose: ``F = K_b^-T [t]x R K_a^-1``. Only the *direction* of
    the translation matters, so a reference with arbitrary scale can be used.
    """
    R, t = T_ab[:3, :3], T_ab[:3, 3]
    tx = np.array([[0.0, -t[2], t[1]], [t[2], 0.0, -t[0]], [-t[1], t[0], 0.0]])
    return np.linalg.inv(K_b).T @ tx @ R @ np.linalg.inv(K_a)


def sampson_error(uv_a: np.ndarray, uv_b: np.ndarray, F: np.ndarray) -> np.ndarray:
    """Epipolar (Sampson) error in pixels of correspondences ``uv_a`` <-> ``uv_b`` (P,2).

    The first-order distance of the pair of pixels from satisfying ``x_b^T F x_a = 0``:
    0 for a perfect correspondence, about the size of the pixel error across the
    epipolar line otherwise. A track error *along* the epipolar line is invisible to it.
    """
    xa = np.concatenate([np.asarray(uv_a, np.float64), np.ones((len(uv_a), 1))], axis=1)
    xb = np.concatenate([np.asarray(uv_b, np.float64), np.ones((len(uv_b), 1))], axis=1)
    Fa = xa @ F.T            # epipolar lines in image b
    Fb = xb @ F              # epipolar lines in image a
    num = np.sum(xb * Fa, axis=1)
    den = Fa[:, 0] ** 2 + Fa[:, 1] ** 2 + Fb[:, 0] ** 2 + Fb[:, 1] ** 2
    with np.errstate(divide="ignore", invalid="ignore"):
        return np.abs(num) / np.sqrt(den)


def epipolar_errors(tracks: Tracks, T_wc_ref: np.ndarray, K_rgb: np.ndarray, a: int, b: int,
                    mask: np.ndarray | None = None,
                    min_baseline: float = MIN_BASELINE_M) -> tuple[np.ndarray, np.ndarray]:
    """Sampson errors (pixels) of the tracks between frames a and b under a reference motion.

    Uses the points visible in both frames (and ``mask[a] & mask[b]`` when a (N,P) mask
    is given). Returns ``(errors (M,), point indices (M,))``; both empty when the
    reference baseline is shorter than ``min_baseline`` *in the reference's own units*
    (the translation direction, and with it the epipolar geometry, is then undefined).
    """
    keep = tracks.vis[a] & tracks.vis[b] & np.isfinite(tracks.uv[a]).all(axis=1) \
        & np.isfinite(tracks.uv[b]).all(axis=1)
    if mask is not None:
        keep &= mask[a] & mask[b]
    points = np.flatnonzero(keep)
    T_ab = relative_pose(T_wc_ref, a, b)
    if len(points) == 0 or np.linalg.norm(T_ab[:3, 3]) < min_baseline:
        return np.zeros(0), np.zeros(0, np.int64)
    F = fundamental_matrix(T_ab, K_rgb[a], K_rgb[b])
    return sampson_error(tracks.uv[a, points], tracks.uv[b, points], F), points


def summarise_px(errors: np.ndarray, gross_px: float = GROSS_PX) -> dict:
    """``n``, ``median``, ``p90`` (pixels) and ``gross_frac`` (share above ``gross_px``)."""
    errors = np.asarray(errors, np.float64)
    errors = errors[np.isfinite(errors)]
    if len(errors) == 0:
        return dict(n=0, median=None, p90=None, gross_frac=None)
    return dict(n=int(len(errors)), median=float(np.median(errors)),
                p90=float(np.percentile(errors, 90)), gross_frac=float(np.mean(errors > gross_px)))


def age_bin_labels() -> list[str]:
    """Names of ``AGE_BINS``, e.g. ``"0-29"`` and ``"180+"``."""
    return [f"{lo}+" if hi is None else f"{lo}-{hi - 1}" for lo, hi in AGE_BINS]


def split_by_age(errors: np.ndarray, age: np.ndarray, gross_px: float = GROSS_PX) -> dict[str, dict]:
    """``summarise_px`` of the errors in each track-age bin (age in frames since the query)."""
    out = {}
    for label, (lo, hi) in zip(age_bin_labels(), AGE_BINS):
        inside = (age >= lo) & (age < (np.inf if hi is None else hi))
        out[label] = summarise_px(errors[inside], gross_px)
    return out


def track_survival(tracks: Tracks, usable: np.ndarray) -> dict:
    """How many tracks there are, frame by frame, and how long they last.

    ``usable`` (N,P) is the mask of observations that pass the point filters (a 3D point
    the solver may use). Returns per-frame counts ``started`` (queried so far),
    ``visible`` (tracker's flag) and ``usable``, and per-point lengths in frames
    ``visible_length`` and ``usable_length`` (points that were never visible excluded).
    """
    n = tracks.n_frames
    started = np.arange(n)[:, None] >= tracks.query_frame[None, :]
    visible = tracks.vis & started
    seen = visible.any(axis=0)
    return dict(started=started.sum(axis=1), visible=visible.sum(axis=1),
                usable=usable.sum(axis=1), visible_length=visible.sum(axis=0)[seen],
                usable_length=usable.sum(axis=0)[seen])


# ------------------------------------------------------------------ depth, no tracks
def confidence_fractions(conf: np.ndarray) -> np.ndarray:
    """Per-frame share of LiDAR pixels at confidence 0, 1 and 2: array (N,3)."""
    return np.stack([(conf == level).mean(axis=(1, 2)) for level in (0, 1, 2)], axis=1)


def _local_range(depth: np.ndarray) -> np.ndarray:
    kernel = np.ones((BAND_KERNEL, BAND_KERNEL), np.uint8)
    return cv2.dilate(depth, kernel) - cv2.erode(depth, kernel)


def warp_depth_error(depth_a: np.ndarray, K_a: np.ndarray, depth_b: np.ndarray, K_b: np.ndarray,
                     T_ab: np.ndarray, mask_a: np.ndarray | None = None,
                     edge_range: float = 0.10, edge_tol: float = 0.05,
                     occlusion_rel: float = 0.05) -> dict:
    """Cross-view depth consistency: warp depth map a into frame b and compare. No tracks.

    Every valid pixel of a is back-projected, moved with ``T_ab`` and projected into b;
    its predicted depth there is compared with the bilinear sample of ``depth_b``. For a
    static scene, exact depth and an exact pose the two agree wherever the surface is
    seen in both frames.

    Occlusion handling: pixels of a within two pixels of a depth step larger than
    ``edge_range`` metres are not used, a target sample whose four neighbours disagree by
    more than ``edge_tol`` is not used, and the summary statistics are medians, which a
    minority of occluded pixels cannot move. The share of compared pixels whose relative
    difference exceeds ``occlusion_rel`` is returned as ``outlier_frac`` (occlusion or a
    gross depth error; the two cannot be told apart here).

    ``mask_a`` (h,w) optionally restricts the source pixels (for example to confident
    LiDAR). Returns ``n`` compared pixels, ``coverage`` (compared / valid source pixels),
    ``abs_median`` (metres), ``rel_median`` (|dz| / z), ``signed_median`` (metres;
    positive = the warped depth is larger than the depth measured in b) and
    ``outlier_frac``; the statistics are None when nothing could be compared.
    """
    Da = np.asarray(depth_a, np.float32)
    Db = np.asarray(depth_b, np.float32)
    source = (Da > 0) & (_local_range(Da) <= edge_range)
    if mask_a is not None:
        source &= mask_a
    n_source = int(source.sum())
    empty = dict(n=0, coverage=0.0, abs_median=None, rel_median=None, signed_median=None,
                 outlier_frac=None)
    if n_source == 0:
        return empty
    X = backproject_depth(Da, K_a)[source.ravel()]
    Xb = X @ T_ab[:3, :3].T + T_ab[:3, 3]
    front = Xb[:, 2] > 0
    uv, z_pred = project(Xb[front], K_b)
    inside = inside_image(uv, Db.shape)
    uv, z_pred = uv[inside], z_pred[inside]
    z_obs, low, high = _neighbours(Db, uv)
    ok = (low > 0) & ((high - low) <= edge_tol * low)
    if not ok.any():
        return empty
    dz = z_pred[ok] - z_obs[ok].astype(np.float64)
    rel = np.abs(dz) / z_obs[ok]
    return dict(n=int(ok.sum()), coverage=float(ok.sum() / n_source),
                abs_median=float(np.median(np.abs(dz))), rel_median=float(np.median(rel)),
                signed_median=float(np.median(dz)), outlier_frac=float(np.mean(rel > occlusion_rel)))


def depth_agreement(depth_1: np.ndarray, K_1: np.ndarray, depth_2: np.ndarray, K_2: np.ndarray,
                    mask_1: np.ndarray | None = None) -> dict:
    """Two depth maps of the *same frame* compared at the pixel centres of the first.

    ``depth_1`` is typically the LiDAR map and ``depth_2`` a model's map at another
    resolution; ``K_1`` / ``K_2`` are their intrinsics. Returns ``n``, ``abs_median``
    (metres), ``rel_median`` and ``signed_median`` (metres; positive = ``depth_2`` is
    larger), or None values when no pixel is valid in both.
    """
    D1 = np.asarray(depth_1, np.float32)
    D2 = np.asarray(depth_2, np.float32)
    h, w = D1.shape
    v, u = np.mgrid[0:h, 0:w]
    uv1 = np.stack([u.ravel(), v.ravel()], axis=1).astype(np.float64)
    A = K_2 @ np.linalg.inv(K_1)
    uv2 = uv1 @ A[:2, :2].T + A[:2, 2]
    keep = (D1.ravel() > 0) & inside_image(uv2, D2.shape)
    if mask_1 is not None:
        keep &= mask_1.ravel()
    z2, low, _ = _neighbours(D2, uv2[keep])
    z1 = D1.ravel()[keep]
    ok = low > 0
    if not ok.any():
        return dict(n=0, abs_median=None, rel_median=None, signed_median=None)
    dz = z2[ok].astype(np.float64) - z1[ok]
    return dict(n=int(ok.sum()), abs_median=float(np.median(np.abs(dz))),
                rel_median=float(np.median(np.abs(dz) / z1[ok])), signed_median=float(np.median(dz)))


def translation_scale_from_depth(depth_a: np.ndarray, K_a: np.ndarray, depth_b: np.ndarray,
                                 K_b: np.ndarray, T_ab: np.ndarray, scales: np.ndarray,
                                 mask_a: np.ndarray | None = None) -> tuple[float | None, np.ndarray]:
    """Which length of the reference translation do the two depth maps themselves prefer?

    The reference rotation is kept and its translation multiplied by each value in
    ``scales``; for each, depth map a is warped into b and the median absolute depth
    difference recorded (``warp_depth_error``). Returns ``(best scale, curve)``, the
    best scale refined by a parabola through the minimum and its two neighbours (None
    when no scale could be evaluated or the minimum is at the end of the range).

    No tracks are involved, so this compares the metric scale of the depth maps with the
    metric scale of the reference translation directly: a value below 1 means the depth
    maps are most consistent with *less* translation than the reference reports. It
    cannot say which of the two is right, it needs a scene with depth relief along the
    direction of motion, and single pairs are noisy; use the median over many pairs.
    """
    curve = np.full(len(scales), np.nan)
    for k, scale in enumerate(scales):
        T = T_ab.copy()
        T[:3, 3] *= scale
        value = warp_depth_error(depth_a, K_a, depth_b, K_b, T, mask_a=mask_a)["abs_median"]
        if value is not None:
            curve[k] = value
    if not np.isfinite(curve).any():
        return None, curve
    k = int(np.nanargmin(curve))
    if k in (0, len(scales) - 1) or not np.isfinite(curve[k - 1:k + 2]).all():
        return None, curve
    left, mid, right = curve[k - 1:k + 2]
    bend = left - 2 * mid + right
    shift = 0.5 * (left - right) / bend if bend > 0 else 0.0
    return float(scales[k] + shift * (scales[k + 1] - scales[k])), curve


# ------------------------------------------------------------------ tracks and depth together
def residual_split(Xa: np.ndarray, Xb: np.ndarray, T_ab: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """Split the 3D residual ``T_ab Xa - Xb`` of each point into ray and lateral parts.

    Returns ``(along (P,), lateral (P,))`` in metres: the signed component along the
    viewing ray of the point in frame b, and the length of the rest. A depth error moves
    a point along its ray; a track error moves it sideways (and changes the sampled
    depth only where the surface is slanted or broken). With a reference ``T_ab`` this
    shows which kind of error dominates the points the solver is given.
    """
    r = Xa @ T_ab[:3, :3].T + T_ab[:3, 3] - Xb
    ray = Xb / np.linalg.norm(Xb, axis=1, keepdims=True)
    along = np.sum(r * ray, axis=1)
    lateral = np.linalg.norm(r - along[:, None] * ray, axis=1)
    return along, lateral


# ------------------------------------------------------------------ swap tests
def reference_projected_tracks(tracks: Tracks, X: np.ndarray, anchor_ok: np.ndarray,
                               T_wc_ref: np.ndarray, K_rgb: np.ndarray) -> tuple[Tracks, np.ndarray]:
    """Tracks whose 2D positions are exact for a reference camera motion (the track swap).

    Each point gets one 3D anchor: its lifted point ``X[i, p]`` (camera frame, from
    ``dtp.geometry.lift_tracks``) in the first frame ``i`` where ``anchor_ok[i, p]`` is
    True, normally the query frame. The anchor is moved to the world with the reference
    pose and projected into every frame with the reference poses. The tracker's
    visibility, confidence and query frames are kept, so the same observations are
    offered to the pipeline; only where they are in the image changes.

    A point without any anchor frame, or projected behind a camera, gets NaN pixels (the
    pipeline then ignores it). Returns ``(tracks, anchor_frame (P,))`` with -1 for points
    that have no anchor.

    The new tracks are exact only as far as the reference poses and the anchor depths
    are: they inherit every error of ``T_wc_ref``, and a result obtained with them must
    not be scored against the same reference as if that were an independent check.
    """
    n, p = tracks.n_frames, tracks.n_points
    ok = anchor_ok & np.isfinite(X).all(axis=2)
    has_anchor = ok.any(axis=0)
    anchor = np.where(has_anchor, ok.argmax(axis=0), -1)
    points = np.flatnonzero(has_anchor)
    Xa = X[anchor[points], points]
    Ta = T_wc_ref[anchor[points]]
    X_world = np.einsum("pij,pj->pi", Ta[:, :3, :3], Xa) + Ta[:, :3, 3]

    uv = np.full((n, p, 2), np.nan, dtype=np.float32)
    for i in range(n):
        X_cam = (X_world - T_wc_ref[i, :3, 3]) @ T_wc_ref[i, :3, :3]
        pixels, z = project(X_cam, K_rgb[i])
        pixels[z <= 0] = np.nan
        uv[i, points] = pixels
    swapped = Tracks(uv=uv, vis=tracks.vis.copy(), conf=tracks.conf.copy(),
                     query_frame=tracks.query_frame.copy(), frame_idx=tracks.frame_idx.copy(),
                     meta=dict(tracks.meta, swap="reference_projected"))
    return swapped, anchor


def pair_swap_chain(tracks: Tracks, X: np.ndarray, valid: np.ndarray, depth: np.ndarray,
                    K_depth: np.ndarray, K_rgb: np.ndarray, conf: np.ndarray | None,
                    K_conf: np.ndarray | None, T_wc_ref: np.ndarray, cfg: dict,
                    timestamps: np.ndarray | None = None) -> tuple[np.ndarray, dict]:
    """The pipeline's chaining with the second pixel of every pair taken from the reference.

    For each frame pair (a, b) the pipeline would solve, the points are the ones the
    original run uses (``valid[a] & valid[b]``) and their 3D positions in a are the
    original ones (``X[a]``: tracker pixel + depth). Only their pixels in b are replaced:
    each point is moved with the reference relative pose and projected into b, depth is
    read there, and the same point filters are applied to that new observation. The pair
    is then solved and chained exactly as in ``dtp.chaining.chain``.

    Compared with ``reference_projected_tracks`` nothing accumulates over the life of a
    track, and the point set stays the one of the original run, so the only thing that
    changes is where the tracker says each point is in the second frame. ``cfg`` is a
    resolved pipeline config (``depth.sampling``, ``filters``, ``solver``, ``chaining``
    are used). Returns ``(T_wc, info)`` like ``chain`` (``info["pairs"]`` records,
    ``n_failed_pairs``, ``median_inliers``). The same circularity warning applies.
    """
    n = tracks.n_frames
    times = np.arange(n, dtype=np.float64) if timestamps is None else np.asarray(timestamps, float)
    chaining = cfg["chaining"]
    T_wc = np.repeat(np.eye(4)[None], n, axis=0)
    records = []
    for a, b in pair_list(n, chaining["mode"], chaining["kf_step"], chaining["step"]):
        points = np.flatnonzero(valid[a] & valid[b])
        T_ref = relative_pose(T_wc_ref, a, b)
        uv_b, z = project(X[a, points] @ T_ref[:3, :3].T + T_ref[:3, 3], K_rgb[b])
        uv_b[z <= 0] = np.nan
        both = Tracks(uv=np.stack([tracks.uv[a, points], uv_b]), vis=np.ones((2, len(points)), bool),
                      conf=np.ones((2, len(points)), np.float32),
                      query_frame=np.zeros(len(points), np.int64))
        frames = [a, b]
        lifted = lift_tracks(both, depth[frames], K_depth[frames], K_rgb[frames],
                             None if conf is None else conf[frames],
                             None if K_conf is None else K_conf[frames],
                             sampling=cfg["depth"]["sampling"])
        usable = filters.combine(both, lifted, cfg["filters"])
        T_ab, record = solve_frame_pair(lifted.X, usable, 0, 1, cfg["solver"])
        record.update(a=int(a), b=int(b))
        if T_ab is None:
            T_wc[b], record["fallback"] = predict_pose(T_wc, times, b)
        else:
            T_wc[b] = T_wc[a] @ np.linalg.inv(T_ab)
            record["fallback"] = None
        records.append(record)
    failed = [r["b"] for r in records if r["failed"]]
    return T_wc, dict(pairs=records, n_failed_pairs=len(failed),
                      median_inliers=float(np.median([r["inlier_count"] for r in records])))


def motion_ratio(T_est: np.ndarray, T_ref: np.ndarray, step: int) -> tuple[float | None, float | None]:
    """How much motion the estimate reports relative to a metric reference, over ``step`` frames.

    Returns ``(translation ratio, rotation ratio)``: the least-squares factor k in
    ``est = k * ref`` for the relative translations, and for the relative rotation
    vectors, of non-overlapping windows of ``step`` frames. 1 = the same amount of
    motion; below 1 = the estimate moves or turns less than the reference. Because the
    rotation ratio needs no depth and no translation scale, comparing the two tells a
    tracker that under-reports image motion (both below 1) from a metric-scale
    disagreement between depth and reference (only the translation ratio off).
    """
    t_est, t_ref, r_est, r_ref = [], [], [], []
    for start in range(0, len(T_est) - step, step):
        A = relative_pose(T_est, start, start + step)
        B = relative_pose(T_ref, start, start + step)
        t_est.append(A[:3, 3])
        t_ref.append(B[:3, 3])
        r_est.append(Rotation.from_matrix(A[:3, :3]).as_rotvec())
        r_ref.append(Rotation.from_matrix(B[:3, :3]).as_rotvec())
    if not t_ref:
        return None, None
    t_est, t_ref, r_est, r_ref = (np.array(v) for v in (t_est, t_ref, r_est, r_ref))
    tt, rr = np.sum(t_ref ** 2), np.sum(r_ref ** 2)
    return (float(np.sum(t_est * t_ref) / tt) if tt > 0 else None,
            float(np.sum(r_est * r_ref) / rr) if rr > 0 else None)


# ------------------------------------------------------------------ statistics
def spearman(x: np.ndarray, y: np.ndarray) -> float | None:
    """Spearman rank correlation of two arrays, ignoring non-finite pairs (None if < 3 left)."""
    x, y = np.asarray(x, np.float64), np.asarray(y, np.float64)
    keep = np.isfinite(x) & np.isfinite(y)
    if keep.sum() < 3:
        return None
    rx, ry = rankdata(x[keep]), rankdata(y[keep])
    if rx.std() == 0 or ry.std() == 0:
        return None
    return float(np.corrcoef(rx, ry)[0, 1])
