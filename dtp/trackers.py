"""Alternative point trackers: BootsTAPIR and LocoTrack on the CoTracker3 query points.

The proposal keeps "other trackers open for comparison (like TAPIR or LocoTrack)". To
compare trackers and nothing else, each one tracks **the same query points** as the
cached CoTracker3 run (``query_set``): the same pixels, started at the same frames,
re-seeded points included. The output is a ``Tracks`` object with the same meaning as
the CoTracker3 one, so the rest of the pipeline cannot tell which tracker made it:

* before a point's query frame: ``vis = False``, ``conf = 0``, ``uv`` = the query pixel;
* at the query frame: ``uv`` = the query pixel itself, ``vis = True``;
* afterwards: the tracker's prediction.

**The comparison is not like for like.** Both models are *offline*: they see the whole
segment, future frames included, and run at their demo resolution of 256x256. The cached
CoTracker3 tracks are *online* (causal, 512 px on the long side).

Both models are run from their official PyTorch code, which is not a pip package: it is
expected in ``<repo>/third_party/tapnet`` and ``<repo>/third_party/LocoTrack`` (or under
``$DTP_THIRD_PARTY``), with the official checkpoints in ``$DTP_CKPT_DIR`` (default
``<third_party>/checkpoints``; downloaded when missing). Torch and the model code are
imported only when tracking runs.

Coordinates: both models use continuous image coordinates where pixel ``i`` covers
``[i, i+1)``, at the network resolution; this package puts pixel centres at integers at
full resolution, so ``x_net = (u + 0.5) * w / W``. Visibility follows the official
demos, ``(1 - sigmoid(occlusion)) * (1 - sigmoid(expected_dist)) > 0.5``, and ``conf`` is
``1 - sigmoid(expected_dist)``, the model's probability that its position is accurate.
"""
from __future__ import annotations

import os
import sys
from pathlib import Path

import cv2
import numpy as np

from .io import REPO_ROOT
from .tracks import Tracks

# name: (checkpoint file, official URL, network resolution (h, w))
TRACKERS = {
    "tapir": ("bootstapir_checkpoint_v2.pt",
              "https://storage.googleapis.com/dm-tapnet/bootstap/bootstapir_checkpoint_v2.pt", (256, 256)),
    "locotrack": ("locotrack_base.ckpt",
                  "https://huggingface.co/datasets/hamacojr/LocoTrack-pytorch-weights/resolve/main/"
                  "locotrack_base.ckpt", (256, 256)),
}
VIS_THRESH = 0.5
LONG_CLIP = 200   # frames; longer clips get smaller batches to bound memory
_MODELS: dict = {}


def third_party_dir() -> Path:
    return Path(os.environ.get("DTP_THIRD_PARTY", REPO_ROOT / "third_party"))


def _checkpoint(name: str) -> Path:
    file_name, url, _ = TRACKERS[name]
    path = Path(os.environ.get("DTP_CKPT_DIR", third_party_dir() / "checkpoints")) / file_name
    if not path.exists():
        import torch
        path.parent.mkdir(parents=True, exist_ok=True)
        torch.hub.download_url_to_file(url, str(path))
    return path


def _add_to_path(folder: Path) -> None:
    if not folder.is_dir():
        raise FileNotFoundError(f"official tracker code not found at {folder}; clone it there or "
                                f"set DTP_THIRD_PARTY")
    if str(folder) not in sys.path:
        sys.path.insert(0, str(folder))


def load_tracker(name: str, device):
    """The official model ``name`` (``"tapir"`` | ``"locotrack"``) on a torch device."""
    import torch
    if name not in TRACKERS:
        raise ValueError(f"unknown tracker {name!r}; choose from {sorted(TRACKERS)}")
    key = (name, str(device))
    if key in _MODELS:
        return _MODELS[key]
    if name == "tapir":
        _add_to_path(third_party_dir() / "tapnet")
        from tapnet.torch import tapir_model
        model = tapir_model.TAPIR(pyramid_level=1)   # the BootsTAPIR setting of the official demo
        model.load_state_dict(torch.load(_checkpoint(name), map_location="cpu", weights_only=True))
    else:
        _add_to_path(third_party_dir() / "LocoTrack" / "locotrack_pytorch")
        from models.locotrack_model import LocoTrack
        state = torch.load(_checkpoint(name), map_location="cpu", weights_only=True)["state_dict"]
        model = LocoTrack(model_size="base")
        model.load_state_dict({k.replace("model.", ""): v for k, v in state.items()})
    _MODELS[key] = model.to(device).eval()
    return _MODELS[key]


# ------------------------------------------------------------------ coordinates
def to_net(uv: np.ndarray, rgb_hw: tuple[int, int], net_hw: tuple[int, int]) -> np.ndarray:
    """Full-resolution pixel-centre ``(u, v)`` -> continuous ``(x, y)`` at network resolution."""
    (H, W), (h, w) = rgb_hw, net_hw
    return (np.asarray(uv, dtype=np.float64) + 0.5) * [w / W, h / H]


def from_net(xy: np.ndarray, rgb_hw: tuple[int, int], net_hw: tuple[int, int]) -> np.ndarray:
    """Inverse of ``to_net``."""
    (H, W), (h, w) = rgb_hw, net_hw
    return np.asarray(xy, dtype=np.float64) * [W / w, H / h] - 0.5


def query_set(tracks: Tracks) -> tuple[np.ndarray, np.ndarray]:
    """``(uv_query (P,2), query_frame (P,))``: where and when each stored track started."""
    start = tracks.query_frame
    return tracks.uv[start, np.arange(len(start))].astype(np.float64), start.copy()


def resize_frames(rgb, hw: tuple[int, int]) -> np.ndarray:
    """(N,h,w,3) uint8 frames shrunk by area averaging; ``rgb`` is any indexable of frames."""
    h, w = hw
    out = np.empty((len(rgb), h, w, 3), np.uint8)
    for i in range(len(rgb)):
        frame = rgb[i]
        out[i] = frame if frame.shape[:2] == (h, w) else cv2.resize(frame, (w, h), interpolation=cv2.INTER_AREA)
    return out


def assemble_tracks(xy_net: np.ndarray, occlusion_logit: np.ndarray, distance_logit: np.ndarray,
                    uv_query: np.ndarray, query_frame: np.ndarray, rgb_hw: tuple[int, int],
                    net_hw: tuple[int, int], frame_idx: np.ndarray | None = None,
                    meta: dict | None = None) -> Tracks:
    """Turn raw model output (N,P,...) into ``Tracks`` with the causal meaning described
    in the module docstring (nothing before the query frame, the query pixel at it)."""
    n, p = occlusion_logit.shape
    start = np.asarray(query_frame, dtype=np.int64)
    uv_query = np.asarray(uv_query, dtype=np.float32)
    accurate = 1.0 / (1.0 + np.exp(np.asarray(distance_logit, dtype=np.float64)))       # 1 - sigmoid
    unoccluded = 1.0 / (1.0 + np.exp(np.asarray(occlusion_logit, dtype=np.float64)))
    before = np.arange(n)[:, None] < start[None, :]
    uv = np.where(before[..., None], uv_query[None], from_net(xy_net, rgb_hw, net_hw)).astype(np.float32)
    vis = (unoccluded * accurate > VIS_THRESH) & ~before
    conf = np.where(before, 0.0, accurate)
    points = np.arange(p)
    uv[start, points] = uv_query
    vis[start, points] = True
    return Tracks(uv, vis, np.clip(conf, 0.0, 1.0), start, frame_idx, dict(meta or {}))


# ------------------------------------------------------------------ inference
def run_offline(name: str, frames_net: np.ndarray, queries_tyx: np.ndarray, device,
                query_chunk: int = 64, point_batch: int = 1024
                ) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """One pass of an offline tracker over a clip.

    ``frames_net`` (N,h,w,3) uint8 at network resolution; ``queries_tyx`` (P,3) rows of
    (frame, y, x) in network coordinates. Returns ``xy`` (N,P,2), occlusion logits (N,P)
    and expected-distance logits (N,P), each averaged over the refinement iterations the
    official demos average.
    """
    import torch
    model = load_tracker(name, device)
    n, p = len(frames_net), len(queries_tyx)
    if n > LONG_CLIP:
        point_batch = max(128, point_batch * LONG_CLIP // n)
    if name == "locotrack":   # frames per ResNet batch; changes memory only, not the result
        model.feature_extractor_chunk_size = 256 if n <= LONG_CLIP else 64
    xy = np.zeros((n, p, 2), np.float32)
    occlusion = np.zeros((n, p), np.float32)
    distance = np.zeros((n, p), np.float32)
    with torch.no_grad():
        video = torch.from_numpy(frames_net).to(device).float().div_(255.0).mul_(2).sub_(1)[None]
        grids = model.get_feature_grids(video, False, None)
        for first in range(0, p, point_batch):
            batch = torch.from_numpy(queries_tyx[first:first + point_batch]).float().to(device)[None]
            features = model.get_query_features(video, False, batch, grids, None)
            out = model.estimate_trajectories(video.shape[-3:-1], False, grids, features, batch, query_chunk)
            every = model.num_pips_iter
            cols = slice(first, first + batch.shape[1])

            def mean(key: str):
                return torch.mean(torch.stack(out[key][every::every]), 0)[0].float().cpu().numpy()

            xy[:, cols] = mean("tracks").transpose(1, 0, 2)
            occlusion[:, cols] = mean("occlusion").T
            distance[:, cols] = mean("expected_dist").T
            del batch, features, out
        del video, grids
    if device.type == "mps":
        torch.mps.empty_cache()
    elif device.type == "cuda":
        torch.cuda.empty_cache()
    return xy, occlusion, distance


def track_queries(rgb, uv_query: np.ndarray, query_frame: np.ndarray, tracker: str,
                  device: str = "auto", frame_idx: np.ndarray | None = None) -> Tracks:
    """Track the given query points through a whole clip with ``tracker``.

    ``rgb`` is an indexable of full-resolution frames (N,H,W,3), for example
    ``Capture.rgb``; ``uv_query`` (P,2) full-resolution pixels and ``query_frame`` (P,)
    clip-local start frames, usually ``query_set(cotracker_tracks)``.
    """
    os.environ.setdefault("PYTORCH_ENABLE_MPS_FALLBACK", "1")
    import torch
    if tracker not in TRACKERS:
        raise ValueError(f"unknown tracker {tracker!r}; choose from {sorted(TRACKERS)}")
    if device == "auto":
        device = "cuda" if torch.cuda.is_available() else "mps" if torch.backends.mps.is_available() else "cpu"
    net_hw = TRACKERS[tracker][2]
    rgb_hw = tuple(rgb[0].shape[:2])
    xy_query = to_net(uv_query, rgb_hw, net_hw)
    queries = np.stack([np.asarray(query_frame, dtype=np.float64), xy_query[:, 1], xy_query[:, 0]], axis=1)
    xy, occlusion, distance = run_offline(tracker, resize_frames(rgb, net_hw), queries, torch.device(device))
    meta = dict(tracker=tracker, mode="offline (bidirectional)", net_hw=list(net_hw),
                queries="same query pixels and start frames as the CoTracker3 tracks", device=str(device))
    return assemble_tracks(xy, occlusion, distance, uv_query, query_frame, rgb_hw, net_hw, frame_idx, meta)
