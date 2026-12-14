"""Other depth sources than the phone's LiDAR: scale alignment and depth accuracy.

Two model depth sources are compared with the LiDAR depth (optional proposal items):

* **PromptDA** takes the RGB frame *and* the LiDAR depth and returns a sharper, denser
  metric depth map. It is a refinement of the LiDAR, so it is metric by construction.
* **Video Depth Anything (VDA)** sees only the RGB video. Its "metric" model outputs
  metres, but nothing ties those metres to this scene, so its scale can be far off and
  may change over time. This is the *monocular scale-alignment problem*.

A monocular depth map can be brought to the LiDAR's scale in three ways, from weakest
to strongest use of the LiDAR (``align_to_lidar``):

    "clip"          one scale for the whole clip   (median of LiDAR / prediction)
    "frame"         one scale per frame            (the same median, frame by frame)
    "frame_affine"  scale and shift per frame      (robust line fit LiDAR ~ s * pred + t)

**Any of these uses the LiDAR**, so an aligned VDA is a LiDAR-assisted source, not a
monocular one. Only the raw VDA output is a pure monocular baseline.

Depth accuracy (``depth_accuracy``, ``accuracy_vs_lidar``) is measured **against the
LiDAR at its confident pixels, and the LiDAR is itself not ground truth**: it is low
resolution, smoothed by the phone, and wrong on thin or shiny objects. The numbers say
how much a source *disagrees with the LiDAR*, not how wrong it is.

``save_model_depth`` / ``resize_depth`` define the on-disk format of a model depth
folder (read by ``dtp.io.load_model_depth``) and are used by ``scripts/infer_depth.py``.
"""
from __future__ import annotations

import json
from pathlib import Path

import cv2
import numpy as np

from .geometry import map_uv, sample_depth, scale_K

ALIGN_MODES = ("clip", "frame", "frame_affine")
MIN_ALIGN_PIXELS = 100   # a frame with fewer usable LiDAR pixels falls back to the clip scale


# ------------------------------------------------------------------ pixel pairing
def paired_samples(pred: np.ndarray, K_pred: np.ndarray, lidar: np.ndarray, K_lidar: np.ndarray,
                   conf: np.ndarray | None = None, min_conf: int = 2, max_depth: float = 4.5
                   ) -> tuple[np.ndarray, np.ndarray]:
    """Depth of one frame from both sources at the confident LiDAR pixels.

    The LiDAR pixels used have ``0 < z < max_depth`` and, when a confidence map is
    given, confidence ``>= min_conf``. Their centres are mapped into the prediction's
    image through the two intrinsics (same camera) and the prediction is read there
    bilinearly. Returns ``(pred_z, lidar_z)``, both (M,), only where both are valid.
    """
    lidar = np.asarray(lidar, dtype=np.float32)
    keep = np.isfinite(lidar) & (lidar > 0) & (lidar < max_depth)
    if conf is not None:
        keep &= np.asarray(conf) >= min_conf
    v, u = np.nonzero(keep)
    if not len(u):
        return np.zeros(0), np.zeros(0)
    uv = map_uv(np.stack([u, v], axis=1), K_lidar, K_pred)
    p = sample_depth(np.asarray(pred, dtype=np.float32), uv, "bilinear").astype(np.float64)
    ok = np.isfinite(p) & (p > 1e-3)
    return p[ok], lidar[v, u].astype(np.float64)[ok]


# ------------------------------------------------------------------ scale fitting
def fit_scale(pred_z: np.ndarray, lidar_z: np.ndarray) -> float:
    """Robust scale ``s`` with ``lidar ~ s * pred``: the median of the per-pixel ratios."""
    pred_z, lidar_z = np.asarray(pred_z, float), np.asarray(lidar_z, float)
    if not len(pred_z):
        return float("nan")
    return float(np.median(lidar_z / pred_z))


def fit_scale_shift(pred_z: np.ndarray, lidar_z: np.ndarray, iters: int = 10) -> tuple[float, float]:
    """Robust line ``lidar ~ s * pred + t``: least squares re-weighted with Huber weights.

    The Huber width is 1.5 robust standard deviations of the residuals, re-estimated
    each round, so a minority of pixels where the two sources disagree (edges, thin
    objects) does not bend the fit.
    """
    p, l = np.asarray(pred_z, float), np.asarray(lidar_z, float)
    if len(p) < 2 or np.ptp(p) < 1e-9:
        return fit_scale(p, l), 0.0
    A = np.stack([p, np.ones_like(p)], axis=1)
    w = np.ones_like(p)
    s, t = 1.0, 0.0
    for _ in range(iters):
        (s, t), *_ = np.linalg.lstsq(A * w[:, None], l * w, rcond=None)
        r = np.abs(l - (s * p + t))
        width = 1.5 * 1.4826 * np.median(r)
        if width < 1e-9:
            break
        w = np.sqrt(np.minimum(1.0, width / np.maximum(r, 1e-12)))
    return float(s), float(t)


def align_to_lidar(pred: np.ndarray, K_pred: np.ndarray, lidar: np.ndarray, K_lidar: np.ndarray,
                   conf: np.ndarray | None = None, mode: str = "frame", min_conf: int = 2,
                   max_depth: float = 4.5) -> tuple[np.ndarray, dict]:
    """Bring model depth maps (N,h,w) to the LiDAR's scale. Returns ``(aligned, info)``.

    ``mode`` is one of ``ALIGN_MODES`` (see the module docstring). A frame with fewer
    than ``MIN_ALIGN_PIXELS`` usable LiDAR pixels gets the clip scale (and no shift).
    Invalid pixels (0) stay 0; a pixel pushed to ``<= 0`` by a shift becomes invalid.
    ``info`` has ``mode``, ``scale`` (N,), ``shift`` (N,), ``clip_scale``,
    ``n_fallback_frames`` and ``uses_lidar = True``.
    """
    if mode not in ALIGN_MODES:
        raise ValueError(f"mode must be one of {ALIGN_MODES}, got {mode!r}")
    n = len(pred)
    pairs = [paired_samples(pred[k], K_pred[k], lidar[k], K_lidar[k],
                            None if conf is None else conf[k], min_conf, max_depth)
             for k in range(n)]
    if not sum(len(p) for p, _ in pairs):
        raise ValueError("no pixel where both the prediction and the LiDAR are valid")
    clip = fit_scale(np.concatenate([p for p, _ in pairs]), np.concatenate([l for _, l in pairs]))
    scale, shift = np.full(n, clip), np.zeros(n)
    enough = np.array([len(p) >= MIN_ALIGN_PIXELS for p, _ in pairs])
    if mode != "clip":
        for k in np.flatnonzero(enough):
            if mode == "frame":
                scale[k] = fit_scale(*pairs[k])
            else:
                scale[k], shift[k] = fit_scale_shift(*pairs[k])
    out = np.zeros(np.shape(pred), dtype=np.float32)
    for k in range(n):
        raw = np.asarray(pred[k], dtype=np.float32)
        moved = raw * np.float32(scale[k]) + np.float32(shift[k])
        out[k] = np.where((raw > 0) & (moved > 0), moved, 0.0)
    info = dict(mode=mode, scale=scale, shift=shift, clip_scale=clip,
                n_fallback_frames=0 if mode == "clip" else int((~enough).sum()), uses_lidar=True)
    return out, info


# ------------------------------------------------------------------ accuracy vs LiDAR
def depth_accuracy(pred_z: np.ndarray, lidar_z: np.ndarray) -> dict:
    """How far a depth source is from the LiDAR on paired samples (LiDAR is not ground truth).

    ``abs_rel``: mean of ``|pred - lidar| / lidar``. ``delta_105`` / ``delta_125``: share
    of samples with ``max(pred / lidar, lidar / pred)`` below 1.05 / 1.25. ``bias_cm``:
    median of ``pred - lidar`` in centimetres (positive = the source is farther).
    ``ratio``: median of ``pred / lidar`` (1 = same scale). ``rmse_cm``; ``n`` samples.
    """
    p, l = np.asarray(pred_z, float), np.asarray(lidar_z, float)
    if not len(p):
        return dict(n=0, abs_rel=None, delta_105=None, delta_125=None, bias_cm=None, ratio=None,
                    rmse_cm=None)
    worst = np.maximum(p / l, l / p)
    return dict(n=int(len(p)), abs_rel=float(np.mean(np.abs(p - l) / l)),
                delta_105=float(np.mean(worst < 1.05)), delta_125=float(np.mean(worst < 1.25)),
                bias_cm=float(100.0 * np.median(p - l)), ratio=float(np.median(p / l)),
                rmse_cm=float(100.0 * np.sqrt(np.mean((p - l) ** 2))))


def accuracy_vs_lidar(pred: np.ndarray, K_pred: np.ndarray, lidar: np.ndarray, K_lidar: np.ndarray,
                      conf: np.ndarray | None = None, min_conf: int = 2, max_depth: float = 4.5,
                      every: int = 1) -> dict:
    """``depth_accuracy`` pooled over every ``every``-th frame of a clip.

    Adds ``ratio_frame_min`` / ``ratio_frame_max``: the range of the per-frame median
    ratio ``pred / lidar``, which shows whether the source's scale wanders over time.
    """
    preds, lidars, ratios = [], [], []
    for k in range(0, len(pred), every):
        p, l = paired_samples(pred[k], K_pred[k], lidar[k], K_lidar[k],
                              None if conf is None else conf[k], min_conf, max_depth)
        preds.append(p)
        lidars.append(l)
        if len(p) >= MIN_ALIGN_PIXELS:
            ratios.append(float(np.median(p / l)))
    out = depth_accuracy(np.concatenate(preds), np.concatenate(lidars))
    out["ratio_frame_min"] = min(ratios) if ratios else None
    out["ratio_frame_max"] = max(ratios) if ratios else None
    return out


# ------------------------------------------------------------------ model-depth folders
def resize_depth(depth: np.ndarray, K: np.ndarray, out_hw: tuple[int, int]
                 ) -> tuple[np.ndarray, np.ndarray]:
    """Shrink depth maps (N,h,w) by area averaging and scale ``K`` (N,3,3) to match.

    An output pixel whose area touches an invalid input pixel becomes invalid, so holes
    are not filled with averaged depth.
    """
    depth = np.asarray(depth, dtype=np.float32)
    h, w = depth.shape[1:]
    H, W = out_hw
    out = np.zeros((len(depth), H, W), np.float32)
    for k, d in enumerate(depth):
        valid = np.isfinite(d) & (d > 0)
        total = cv2.resize(np.where(valid, d, 0).astype(np.float32), (W, H), interpolation=cv2.INTER_AREA)
        cover = cv2.resize(valid.astype(np.float32), (W, H), interpolation=cv2.INTER_AREA)
        out[k] = np.where(cover > 0.999, total / np.maximum(cover, 1e-6), 0.0)
    return out, scale_K(K, W / w, H / h)


def save_model_depth(directory: str | Path, depth: np.ndarray, K: np.ndarray,
                     frame_idx: np.ndarray, notes: dict | None = None) -> Path:
    """Write a model-depth folder: ``depth.npy`` (float16 metres, 0 = invalid), ``K.npy``
    at that resolution, ``frame_idx.npy`` (global frame indices) and ``notes.json``."""
    d = Path(directory)
    depth = np.asarray(depth, dtype=np.float32)
    K, frame_idx = np.asarray(K, dtype=np.float64), np.asarray(frame_idx, dtype=np.int64)
    if depth.ndim != 3 or K.shape != (len(depth), 3, 3) or frame_idx.shape != (len(depth),):
        raise ValueError("depth (N,h,w), K (N,3,3) and frame_idx (N,) must agree")
    d.mkdir(parents=True, exist_ok=True)
    np.save(d / "depth.npy", np.where(np.isfinite(depth) & (depth > 0), depth, 0).astype(np.float16))
    np.save(d / "K.npy", K)
    np.save(d / "frame_idx.npy", frame_idx)
    meta = dict(units="metres", dtype="float16", invalid=0, resolution_hw=list(depth.shape[1:]),
                n_frames=int(len(depth)), **(notes or {}))
    (d / "notes.json").write_text(json.dumps(meta, indent=2, default=float) + "\n")
    return d
