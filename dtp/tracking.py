"""Point tracking with CoTracker3: choosing query points, tracking, re-seeding.

This is how the cached ``tracks.npz`` files were produced (their ``meta`` records the
same settings), packaged so a new capture can be tracked from scratch:

1. **Choose query points** on the segment's first frame (``select_points``): the
   strongest Shi-Tomasi corner in each cell of a regular grid, so points are both
   textured and spread over the image, and only where the LiDAR depth is usable (valid,
   high confidence, not too far, not next to a depth discontinuity).
2. **Track** them through the segment with CoTracker3 in online (causal, sliding
   window) mode on frames resized to 512 px on the long side (``cotracker_online``).
   ``vis`` is the upstream rule ``visibility * confidence > 0.6``; ``conf`` keeps the
   raw confidence.
3. **Re-seed** every 30 frames (``track_segment``): the image is divided into an 8x6
   grid; a cell whose number of visible tracks fell below 60 % of its starting count
   gets new query points on that frame, tracked from there to the end. The total is
   capped (3000) and the remaining budget is rationed over the remaining re-seed times.

Torch and the ``cotracker`` package are imported only when tracking actually runs, so
importing this module is cheap. The checkpoint ``scaled_online.pth`` is looked up in
``$DTP_CKPT_DIR`` (default ``<repo>/third_party/checkpoints``) and downloaded from the
official Hugging Face repository when missing.
"""
from __future__ import annotations

import os
from pathlib import Path

import cv2
import numpy as np
from scipy.spatial import cKDTree

from .io import REPO_ROOT
from .tracks import Tracks

CKPT_NAME = "scaled_online.pth"
CKPT_URL = "https://huggingface.co/facebook/cotracker3/resolve/main/" + CKPT_NAME
VIS_THRESH = 0.6          # on visibility * confidence, the upstream online predictor's rule
SUPPORT_GRID = 6          # upstream appends a 6x6 grid of helper points to every query batch
WINDOW = 16               # frames per online window
MAX_POINT_FRAMES = 25000  # points x frames per forward pass (keeps memory bounded)


# ------------------------------------------------------------------ query-point selection
def depth_valid_mask(depth: np.ndarray, conf: np.ndarray | None = None, edge_px: int = 2,
                     max_depth: float = 4.5, edge_rel: float = 0.05, min_conf: int = 2) -> np.ndarray:
    """(h,w) mask of depth pixels that are safe places to start a track.

    A pixel is dropped when its depth is invalid or beyond ``max_depth``, its confidence
    is below ``min_conf``, or it lies within ``edge_px`` pixels of a discontinuity
    (depth gradient above ``edge_rel * z`` per pixel, or a neighbouring invalid pixel).
    """
    z = np.asarray(depth, np.float32)
    valid = np.isfinite(z) & (z > 0) & (z <= max_depth)
    if conf is not None:
        valid &= np.asarray(conf) >= min_conf
    zf = np.where(np.isfinite(z) & (z > 0), z, 0).astype(np.float32)
    gx = cv2.Sobel(zf, cv2.CV_32F, 1, 0, ksize=3) / 8.0
    gy = cv2.Sobel(zf, cv2.CV_32F, 0, 1, ksize=3) / 8.0
    near_hole = cv2.dilate((zf <= 0).astype(np.uint8), np.ones((3, 3), np.uint8)) > 0
    edge = (np.sqrt(gx * gx + gy * gy) > edge_rel * np.maximum(zf, 1e-3)) | near_hole
    if edge_px > 0:
        k = 2 * edge_px + 1
        edge = cv2.dilate(edge.astype(np.uint8), np.ones((k, k), np.uint8)) > 0
    return valid & ~edge


def _mask_at_rgb(mask: np.ndarray, hw_rgb: tuple[int, int], K_rgb: np.ndarray,
                 K_depth: np.ndarray) -> np.ndarray:
    """A depth-resolution mask looked up at every RGB pixel (nearest depth pixel)."""
    H, W = hw_rgb
    h, w = mask.shape
    cols = np.round((np.arange(W) - K_rgb[0, 2]) / K_rgb[0, 0] * K_depth[0, 0] + K_depth[0, 2]).astype(np.int64)
    rows = np.round((np.arange(H) - K_rgb[1, 2]) / K_rgb[1, 1] * K_depth[1, 1] + K_depth[1, 2]).astype(np.int64)
    out = mask[np.clip(rows, 0, h - 1)][:, np.clip(cols, 0, w - 1)]
    return out & ((rows >= 0) & (rows < h))[:, None] & ((cols >= 0) & (cols < w))[None, :]


def _suppress(uv: np.ndarray, score: np.ndarray, radius: float) -> np.ndarray:
    """Greedy non-maximum suppression: indices kept, strongest first, none within ``radius``."""
    if len(uv) == 0 or radius <= 0:
        return np.arange(len(uv))
    tree = cKDTree(uv)
    alive = np.ones(len(uv), bool)
    keep = []
    for i in np.argsort(-score, kind="stable"):
        if alive[i]:
            keep.append(i)
            alive[tree.query_ball_point(uv[i], radius)] = False
    return np.asarray(keep, np.int64)


def select_points(rgb: np.ndarray, depth: np.ndarray | None = None, conf: np.ndarray | None = None,
                  K_rgb: np.ndarray | None = None, K_depth: np.ndarray | None = None,
                  n: int = 1500, nms_radius: float = 16, edge_px: int = 2, max_depth: float = 4.5,
                  border: int = 8) -> np.ndarray:
    """Up to ``n`` query points (P,2) float32 (u, v) at RGB resolution on one frame.

    The image is cut into square cells sized so that about ``n`` of them fall on usable
    area, and the pixel with the strongest Shi-Tomasi corner response in each cell is
    taken; points closer than ``nms_radius`` px to a stronger one are dropped and the
    cell size is shrunk (up to six rounds) until ``n`` points are found. With ``depth``
    (and ``K_rgb``, ``K_depth``), only pixels passing ``depth_valid_mask`` are eligible.
    """
    gray = cv2.cvtColor(rgb, cv2.COLOR_RGB2GRAY) if rgb.ndim == 3 else rgb
    H, W = gray.shape
    if depth is None:
        mask = np.ones((H, W), bool)
    else:
        mask = _mask_at_rgb(depth_valid_mask(depth, conf, edge_px, max_depth), (H, W), K_rgb, K_depth)
    if not mask.any() or n <= 0:
        return np.zeros((0, 2), np.float32)
    response = np.where(mask, cv2.cornerMinEigenVal(gray, blockSize=7, ksize=3), -1.0)
    response[:border] = response[-border:] = -1
    response[:, :border] = response[:, -border:] = -1
    cell = max(np.sqrt(H * W * max(mask.mean(), 1e-3) / n), 2.0)
    best_uv, best_score = np.zeros((0, 2)), np.zeros(0)
    for _ in range(6):
        rows, cols, size = int(np.ceil(H / cell)), int(np.ceil(W / cell)), int(np.ceil(cell))
        padded = np.full((rows * size, cols * size), -1.0, np.float32)
        padded[:H, :W] = response
        blocks = padded.reshape(rows, size, cols, size).transpose(0, 2, 1, 3).reshape(rows, cols, -1)
        arg = blocks.argmax(-1)
        score = np.take_along_axis(blocks, arg[..., None], -1)[..., 0]
        dy, dx = np.divmod(arg, size)
        v = np.arange(rows)[:, None] * size + dy
        u = np.arange(cols)[None, :] * size + dx
        ok = score >= 0
        uv, sc = np.stack([u[ok], v[ok]], axis=1).astype(np.float64), score[ok]
        keep = _suppress(uv, sc, nms_radius)
        uv, sc = uv[keep], sc[keep]
        if len(uv) > len(best_uv):
            best_uv, best_score = uv, sc
        if len(uv) >= n or cell <= max(nms_radius, 2):
            break
        cell = max(cell * np.sqrt(len(uv) / n) * 0.95, max(nms_radius, 2))
    if len(best_uv) > n:
        best_uv = best_uv[np.argsort(-best_score, kind="stable")[:n]]
    return np.asarray(best_uv, np.float32).reshape(-1, 2)


# ------------------------------------------------------------------ CoTracker3 online
def model_size(H: int, W: int, resize_long: int | None) -> tuple[int, int]:
    """Network input (h, w): long side ``resize_long``, both sides multiples of 16."""
    s = 1.0 if resize_long is None else resize_long / max(H, W)
    return max(16, int(round(H * s / 16)) * 16), max(16, int(round(W * s / 16)) * 16)


def _pick_device(device: str):
    import torch
    if device != "auto":
        return torch.device(device)
    if torch.cuda.is_available():
        return torch.device("cuda")
    if torch.backends.mps.is_available():
        return torch.device("mps")
    return torch.device("cpu")


_MODELS: dict = {}


def load_cotracker_online(device: str = "auto"):
    """The CoTracker3 online model on ``device`` (built once per device, then reused)."""
    os.environ.setdefault("PYTORCH_ENABLE_MPS_FALLBACK", "1")
    import torch
    from cotracker.models.build_cotracker import build_cotracker

    dev = _pick_device(device)
    if str(dev) not in _MODELS:
        ckpt = Path(os.environ.get("DTP_CKPT_DIR", REPO_ROOT / "third_party" / "checkpoints")) / CKPT_NAME
        if not ckpt.exists():
            ckpt.parent.mkdir(parents=True, exist_ok=True)
            torch.hub.download_url_to_file(CKPT_URL, str(ckpt))
        _MODELS[str(dev)] = build_cotracker(str(ckpt), offline=False, window_len=WINDOW).to(dev).eval()
    return _MODELS[str(dev)], dev


def cotracker_online(frames: np.ndarray, queries: np.ndarray, device: str = "auto"
                     ) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Track ``queries`` (P,3) = (frame, u, v) through ``frames`` (T,h,w,3) uint8.

    ``frames`` must already be at the network resolution (sides multiples of 16) and the
    query pixels at that resolution. Returns ``uv`` (T,P,2), ``vis`` (T,P) bool and raw
    ``conf`` (T,P). Frames before a point's query frame carry the query pixel, vis False
    and conf 0; at the query frame the point is the query itself and visible.
    """
    import torch
    from cotracker.models.core.model_utils import get_points_on_a_grid

    model, dev = load_cotracker_online(device)
    T, h, w, _ = frames.shape
    model.model_resolution = (h, w)
    queries = np.asarray(queries, np.float64).reshape(-1, 3)
    P = len(queries)
    support = get_points_on_a_grid(SUPPORT_GRID, (h, w))[0].numpy().astype(np.float64)
    support = np.concatenate([np.zeros((len(support), 1)), support], axis=1)
    uv = np.zeros((T, P, 2), np.float32)
    vis = np.zeros((T, P), bool)
    conf = np.zeros((T, P), np.float32)
    batch = max(64, MAX_POINT_FRAMES // WINDOW)
    for start in range(0, P, batch):
        q = queries[start:start + batch]
        q_all = torch.from_numpy(np.concatenate([q, support], axis=0)).float().to(dev)[None]
        model.init_video_online_processing()
        first = 0
        with torch.no_grad():
            while True:
                window = torch.from_numpy(frames[first:first + WINDOW]).to(dev)
                window = window.permute(0, 3, 1, 2)[None].float()
                coords, visibility, confidence, _ = model(video=window, queries=q_all, iters=6,
                                                          is_online=True)
                if first + WINDOW >= T:
                    break
                first += WINDOW // 2
        c_uv = coords[0, :, :len(q)].float().cpu().numpy()
        c_vis = visibility[0, :, :len(q)].float().cpu().numpy()
        c_conf = confidence[0, :, :len(q)].float().cpu().numpy()
        model.init_video_online_processing()  # drop the cached state
        before = np.arange(T)[:, None] < q[None, :, 0]
        sl = slice(start, start + len(q))
        uv[:, sl] = np.where(before[..., None], q[None, :, 1:], c_uv)
        vis[:, sl] = ((c_vis * c_conf) > VIS_THRESH) & ~before
        conf[:, sl] = np.clip(np.where(before, 0.0, c_conf), 0, 1)
    at = queries[:, 0].astype(np.int64)
    uv[at, np.arange(P)] = queries[:, 1:]
    vis[at, np.arange(P)] = True
    return uv, vis, conf


# ------------------------------------------------------------------ segment tracking
def _cell_counts(uv: np.ndarray, hw: tuple[int, int], grid: tuple[int, int]) -> tuple[np.ndarray, np.ndarray]:
    """Grid-cell id of each point (-1 outside the image) and the number of points per cell."""
    (H, W), (gx, gy) = hw, grid
    u, v = uv[:, 0], uv[:, 1]
    inside = np.isfinite(u) & np.isfinite(v) & (u >= 0) & (u < W) & (v >= 0) & (v < H)
    cx = np.clip((np.nan_to_num(u) * gx / W).astype(np.int64), 0, gx - 1)
    cy = np.clip((np.nan_to_num(v) * gy / H).astype(np.int64), 0, gy - 1)
    cell = np.where(inside, cy * gx + cx, -1)
    return cell, np.bincount(cell[cell >= 0], minlength=gx * gy)


def track_segment(rgb, depth: np.ndarray, conf: np.ndarray | None, K_rgb: np.ndarray,
                  K_depth: np.ndarray, n_points: int = 1500, reseed_every: int = 30,
                  min_alive_frac: float = 0.6, resize_long: int = 512,
                  grid: tuple[int, int] = (8, 6), max_points: int = 3000, min_sep: float = 12.0,
                  target_floor_frac: float = 0.25, edge_px: int = 2, max_depth: float = 4.5,
                  device: str = "auto", verbose: bool = True) -> Tracks:
    """Track one segment with re-seeding (see the module docstring). Returns ``Tracks``.

    ``rgb`` is an indexable (N,H,W,3) uint8 sequence (``dtp.io.VideoFrames`` works),
    ``depth`` / ``conf`` / ``K_rgb`` / ``K_depth`` are the segment's per-frame arrays.
    ``uv`` is returned at full RGB resolution; ``meta`` records the settings and the
    re-seeding log. The defaults are the settings of the cached tracks.
    """
    N = len(rgb)
    H, W = rgb[0].shape[:2]
    h, w = model_size(H, W, resize_long)
    sx, sy = w / W, h / H
    say = (lambda *a: print("[track]", *a, flush=True)) if verbose else (lambda *a: None)
    reseed_times = list(range(reseed_every, N, reseed_every)) if reseed_every > 0 else []
    small = np.empty((N, h, w, 3), np.uint8)
    full = {}
    for i in range(N):
        frame = rgb[i]
        small[i] = cv2.resize(frame, (w, h), interpolation=cv2.INTER_AREA)
        if i == 0 or i in reseed_times:
            full[i] = frame
    say(f"decoded {N} frames {W}x{H} -> {w}x{h}")

    def select(t: int) -> np.ndarray:
        return select_points(full[t], depth[t], None if conf is None else conf[t], K_rgb[t],
                             K_depth[t], n=n_points, edge_px=edge_px, max_depth=max_depth)

    def run(t: int, query_uv: np.ndarray):
        """Track points started on frame t over frames [t, N); arrays cover all N frames."""
        q = np.zeros((len(query_uv), 3))
        q[:, 1] = (query_uv[:, 0] + 0.5) * sx - 0.5
        q[:, 2] = (query_uv[:, 1] + 0.5) * sy - 0.5
        s_uv, s_vis, s_conf = cotracker_online(small[t:], q, device)
        uv = np.repeat(query_uv[None].astype(np.float32), N, axis=0)
        vis = np.zeros((N, len(query_uv)), bool)
        cf = np.zeros((N, len(query_uv)), np.float32)
        uv[t:, :, 0] = (s_uv[..., 0] + 0.5) / sx - 0.5
        uv[t:, :, 1] = (s_uv[..., 1] + 0.5) / sy - 0.5
        uv[t] = query_uv
        vis[t:], cf[t:] = s_vis, s_conf
        return uv, vis, cf

    seeds = select(0)
    if len(seeds) == 0:
        raise RuntimeError("no usable query points on the first frame")
    uv, vis, cf = run(0, seeds)
    query_frame = np.zeros(len(seeds), np.int64)
    say(f"frame 0: {len(seeds)} points")
    _, start_counts = _cell_counts(seeds, (H, W), grid)
    target = np.maximum(start_counts.astype(np.float64), target_floor_frac * start_counts.mean())

    log = []
    for t in reseed_times:
        total = uv.shape[1]
        if total >= max_points:
            log.append(dict(t=t, added=0, deficient=0, capped=True))
            continue
        alive = vis[t]
        _, counts = _cell_counts(uv[t][alive], (H, W), grid)
        deficient = counts < min_alive_frac * target
        if not deficient.any():
            log.append(dict(t=t, added=0, deficient=0, alive=int(alive.sum())))
            continue
        candidates = select(t)
        if len(candidates) and alive.any():  # not on top of a track that is still alive
            distance, _ = cKDTree(uv[t][alive]).query(candidates, k=1)
            candidates = candidates[distance >= min_sep]
        cells, _ = _cell_counts(candidates, (H, W), grid)
        need = np.where(deficient, np.ceil(target - counts), 0).astype(np.int64)
        budget = (max_points - total) // sum(1 for other in reseed_times if other >= t)
        pools = {c: list(np.flatnonzero(cells == c)[:need[c]])
                 for c in np.argsort(counts / target, kind="stable") if deficient[c]}
        chosen: list[int] = []
        while len(chosen) < budget and any(pools.values()):  # most depleted cells first
            for c in pools:
                if pools[c] and len(chosen) < budget:
                    chosen.append(pools[c].pop(0))
        new = candidates[np.asarray(sorted(chosen), np.int64)]
        if len(new):
            u2, v2, c2 = run(t, new)
            uv = np.concatenate([uv, u2], axis=1)
            vis = np.concatenate([vis, v2], axis=1)
            cf = np.concatenate([cf, c2], axis=1)
            query_frame = np.concatenate([query_frame, np.full(len(new), t, np.int64)])
        log.append(dict(t=t, alive=int(alive.sum()), deficient=int(deficient.sum()), added=len(new)))
        say(f"frame {t}: {int(alive.sum())} alive, {int(deficient.sum())} thin cells, "
            f"+{len(new)} points (total {uv.shape[1]})")

    meta = dict(tracker="cotracker3", mode="online", resize_long=resize_long, model_hw=[h, w],
                rgb_hw=[H, W], vis_rule=f"vis*conf>{VIS_THRESH}",
                select=dict(method="shitomasi+grid", n_points=n_points, edge_px=edge_px,
                            max_depth=max_depth),
                reseed=dict(every=reseed_every, min_alive_frac=min_alive_frac, grid=list(grid),
                            max_points=max_points, log=log))
    return Tracks(uv, vis, cf, query_frame, meta=meta)
