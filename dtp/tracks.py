"""Point tracks: the container every stage shares, and its ``tracks.npz`` file format.

``tracks.npz`` holds, for a segment of N frames and P tracked points:

    uv           (N, P, 2) float32   pixel (u, v) at RGB resolution
    vis          (N, P)    bool      the tracker's "visible" flag
    conf         (N, P)    float32   the tracker's raw confidence in [0, 1]
    query_frame  (P,)      int64     segment-local frame at which the point was started
    frame_idx    (N,)      int64     global frame index of each row
    meta         ()        str       JSON: tracker, settings, re-seeding log (optional)

For the CoTracker3 online tracks used here ``vis`` is the upstream rule
``visibility * confidence > 0.6``. Points are only meaningful from their ``query_frame``
onwards (the online tracker is causal), which ``vis`` already encodes as False.
"""
from __future__ import annotations

import json
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np


@dataclass
class Tracks:
    uv: np.ndarray            # (N, P, 2) float32 pixel coordinates at RGB resolution
    vis: np.ndarray           # (N, P) bool
    conf: np.ndarray          # (N, P) float32 in [0, 1]
    query_frame: np.ndarray   # (P,) int64, segment-local
    frame_idx: np.ndarray | None = None   # (N,) int64 global frame indices
    meta: dict = field(default_factory=dict)

    def __post_init__(self) -> None:
        self.uv = np.asarray(self.uv, dtype=np.float32)
        self.vis = np.asarray(self.vis, dtype=bool)
        self.conf = np.asarray(self.conf, dtype=np.float32)
        self.query_frame = np.asarray(self.query_frame, dtype=np.int64)
        n, p = self.vis.shape
        if self.uv.shape != (n, p, 2) or self.conf.shape != (n, p) or self.query_frame.shape != (p,):
            raise ValueError(f"inconsistent track shapes: uv {self.uv.shape}, vis {self.vis.shape}, "
                             f"conf {self.conf.shape}, query_frame {self.query_frame.shape}")
        if self.frame_idx is None:
            self.frame_idx = np.arange(n, dtype=np.int64)
        self.frame_idx = np.asarray(self.frame_idx, dtype=np.int64)
        if self.frame_idx.shape != (n,):
            raise ValueError(f"frame_idx must have shape ({n},), got {self.frame_idx.shape}")

    @property
    def n_frames(self) -> int:
        return self.uv.shape[0]

    @property
    def n_points(self) -> int:
        return self.uv.shape[1]

    def subset(self, points) -> "Tracks":
        """Keep a subset of the points (index array or boolean mask over P)."""
        return Tracks(self.uv[:, points], self.vis[:, points], self.conf[:, points],
                      self.query_frame[points], self.frame_idx, dict(self.meta))


def save_tracks(path: str | Path, tracks: Tracks) -> None:
    """Write ``tracks`` in the ``tracks.npz`` format described in the module docstring."""
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    np.savez_compressed(path, uv=tracks.uv, vis=tracks.vis, conf=tracks.conf,
                        query_frame=tracks.query_frame, frame_idx=tracks.frame_idx,
                        meta=json.dumps(tracks.meta))


def load_tracks(path: str | Path) -> Tracks:
    """Read a ``tracks.npz`` file."""
    path = Path(path)
    if not path.is_file():
        raise FileNotFoundError(f"tracks file not found: {path}")
    with np.load(path, allow_pickle=False) as z:
        meta = json.loads(str(z["meta"])) if "meta" in z.files else {}
        frame_idx = z["frame_idx"] if "frame_idx" in z.files else None
        return Tracks(z["uv"], z["vis"], z["conf"], z["query_frame"], frame_idx, meta)
