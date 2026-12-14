"""Reading a capture: Stray Scanner folders, segment configs, cached artefacts.

A *capture* is one Stray Scanner recording
(https://github.com/strayrobots/scanner/blob/main/docs/format.md)::

    rgb.mp4               HEVC video, e.g. 1920x1440
    depth/000000.png      uint16 LiDAR depth in millimetres, 256x192, 0 = invalid
    confidence/000000.png uint8 ARKit confidence, 0 / 1 / 2 (2 = high)
    odometry.csv          timestamp, frame, x, y, z, qx, qy, qz, qw, fx, fy, cx, cy
    camera_matrix.csv     3x3 K of the last frame at RGB resolution (fallback only)

It is described by ``configs/<capture>.json``: where the folder is (relative to the
repository root), the named segments as ``start`` (inclusive) / ``end`` (exclusive)
global frame indices, and the capture-level depth limits.

Two facts about this format that are easy to get wrong:

* **Poses are already OpenCV.** The app multiplies ARKit's rotation by a 180 degree turn
  about x before writing, so the stored quaternion + position is an OpenCV
  camera-to-world pose and must not be flipped again.
* **The video is one frame short.** iPhone HEVC exports drop the first frame, so the
  video has one frame fewer than there are odometry rows / depth files, and video frame
  ``k`` belongs to row ``k + 1``. Every *frame index* in this package is a video frame
  index; ``video_offset`` (1 for such exports, else 0) converts it to a row.

Heavy artefacts that are expensive to recompute (tracks, pseudo ground truth, model depth)
live under ``cache/<capture>/<segment>/``; small outputs go to ``results/<capture>/``.
"""
from __future__ import annotations

import csv
import json
import warnings
from dataclasses import dataclass
from pathlib import Path

import cv2
import numpy as np
from scipy.spatial.transform import Rotation

from .geometry import scale_K

# The repository root: configs/, data/, cache/, results/ and third_party/ sit directly under it.
REPO_ROOT = Path(__file__).resolve().parents[1]
CONFIG_DIR = REPO_ROOT / "configs"


# ------------------------------------------------------------------ configs and paths
def load_capture_config(capture: str | Path) -> dict:
    """Read ``configs/<capture>.json`` (or an explicit path to such a file).

    The returned dict gains two keys: ``name`` (the file stem, used for cache and result
    folders) and ``path`` (the absolute capture folder).
    """
    path = Path(capture)
    if path.suffix != ".json":
        path = CONFIG_DIR / f"{capture}.json"
    if not path.is_file():
        known = sorted(p.stem for p in CONFIG_DIR.glob("*.json") if p.stem != "default")
        raise FileNotFoundError(f"no capture config {path}; known captures: {known}")
    cfg = json.loads(path.read_text())
    folder = Path(cfg["capture"])
    cfg["name"] = path.stem
    cfg["path"] = str(folder if folder.is_absolute() else REPO_ROOT / folder)
    return cfg


def segment_names(capture_cfg: dict) -> list[str]:
    """Segment names in the order they appear in the capture config."""
    return list(capture_cfg["segments"])


def segment_frames(capture_cfg: dict, segment: str) -> np.ndarray:
    """Global frame indices ``start .. end-1`` of one named segment."""
    if segment not in capture_cfg["segments"]:
        raise KeyError(f"unknown segment {segment!r}; available: {segment_names(capture_cfg)}")
    seg = capture_cfg["segments"][segment]
    start, end = int(seg["start"]), int(seg["end"])
    if not 0 <= start < end:
        raise ValueError(f"segment {segment!r} needs 0 <= start < end, got {start}, {end}")
    return np.arange(start, end, dtype=np.int64)


def cache_dir(capture: str, segment: str | None = None) -> Path:
    """``cache/<capture>[/<segment>]``: cached heavy artefacts (not committed)."""
    base = REPO_ROOT / "cache" / capture
    return base if segment is None else base / segment


def results_dir(capture: str, segment: str | None = None) -> Path:
    """``results/<capture>[/<segment>]``: small outputs that are committed."""
    base = REPO_ROOT / "results" / capture
    return base if segment is None else base / segment


# ------------------------------------------------------------------ odometry
def read_odometry(path: str | Path) -> dict:
    """Parse ``odometry.csv``.

    Returns ``timestamp`` (N,), ``frame`` (N,) file numbers, ``T_wc`` (N,4,4) OpenCV
    camera-to-world poses exactly as stored, and ``K`` (N,3,3) per-frame intrinsics at
    RGB resolution (``None`` when the file has no fx/fy/cx/cy columns).
    """
    with open(path, newline="") as f:
        rows = [[c.strip() for c in r] for r in csv.reader(f) if any(c.strip() for c in r)]
    col = {name: i for i, name in enumerate(rows[0])}
    body = rows[1:]

    def column(name: str) -> np.ndarray:
        i = col[name]
        return np.array([float(r[i]) if i < len(r) and r[i] else np.nan for r in body])

    n = len(body)
    T = np.tile(np.eye(4), (n, 1, 1))
    quat = np.stack([column(c) for c in ("qx", "qy", "qz", "qw")], axis=1)
    T[:, :3, :3] = Rotation.from_quat(quat).as_matrix()
    T[:, :3, 3] = np.stack([column(c) for c in ("x", "y", "z")], axis=1)
    K = None
    if all(c in col for c in ("fx", "fy", "cx", "cy")):
        f4 = np.stack([column(c) for c in ("fx", "fy", "cx", "cy")], axis=1)
        if np.isfinite(f4).all():
            K = np.tile(np.eye(3), (n, 1, 1))
            K[:, 0, 0], K[:, 1, 1], K[:, 0, 2], K[:, 1, 2] = f4.T
    frame = column("frame").astype(np.int64) if "frame" in col else np.arange(n)
    return dict(timestamp=column("timestamp"), frame=frame, T_wc=T, K=K)


# ------------------------------------------------------------------ video
class VideoFrames:
    """Lazy RGB frames of an mp4: ``frames[i]`` decodes video frame ``indices[i]``.

    Behaves like a read-only ``(N, H, W, 3)`` uint8 array for integer, slice and
    integer-array indexing. Decoding is sequential under the hood (seeking in HEVC is not
    frame-exact), so read frames in increasing order when you can.
    """

    def __init__(self, path: str | Path, indices: np.ndarray, hw: tuple[int, int]):
        self.path = str(path)
        self.indices = np.asarray(indices, dtype=np.int64)
        self.hw = (int(hw[0]), int(hw[1]))
        self._cap: cv2.VideoCapture | None = None
        self._next = 0  # index of the frame the next read() returns

    def __len__(self) -> int:
        return len(self.indices)

    @property
    def shape(self) -> tuple[int, int, int, int]:
        return (len(self), self.hw[0], self.hw[1], 3)

    def _decode(self, j: int) -> np.ndarray:
        if self._cap is None or j < self._next:
            if self._cap is not None:
                self._cap.release()
            self._cap = cv2.VideoCapture(self.path)
            if not self._cap.isOpened():
                raise IOError(f"cannot open {self.path}")
            self._next = 0
        while self._next < j:
            if not self._cap.grab():
                raise IndexError(f"video frame {j} is not available in {self.path}")
            self._next += 1
        ok, bgr = self._cap.read()
        if not ok:
            raise IndexError(f"video frame {j} is not available in {self.path}")
        self._next += 1
        return cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)

    def __getitem__(self, key):
        if isinstance(key, (int, np.integer)):
            return self._decode(int(self.indices[key]))
        wanted = self.indices[key]
        out = np.empty((len(wanted), self.hw[0], self.hw[1], 3), np.uint8)
        for k in np.argsort(wanted, kind="stable"):  # decode in increasing order
            out[k] = self._decode(int(wanted[k]))
        return out


def count_video_frames(path: str | Path) -> tuple[int, int, int]:
    """``(n_frames, height, width)`` of a video.

    iPhone HEVC headers can overstate the frame count, so the count is walked back to the
    last frame that can actually be grabbed.
    """
    cap = cv2.VideoCapture(str(path))
    if not cap.isOpened():
        raise IOError(f"cannot open {path}")
    width = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH))
    height = int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
    n = int(cap.get(cv2.CAP_PROP_FRAME_COUNT))
    for _ in range(8):
        if n <= 0:
            break
        cap.set(cv2.CAP_PROP_POS_FRAMES, n - 1)
        if cap.grab():
            break
        n -= 1
    cap.release()
    return n, height, width


# ------------------------------------------------------------------ capture
@dataclass
class Capture:
    """Frames of one Stray Scanner recording (all of it, or a selection of frames)."""

    name: str
    frame_idx: np.ndarray            # (N,) global (video) frame index of each entry
    timestamps: np.ndarray           # (N,) seconds
    depth: np.ndarray                # (N,h,w) float32 metres, 0 = invalid (LiDAR resolution)
    conf: np.ndarray | None          # (N,h,w) uint8 ARKit confidence 0/1/2, None if absent
    K_rgb: np.ndarray                # (N,3,3) intrinsics at RGB resolution
    K_depth: np.ndarray              # (N,3,3) intrinsics at depth resolution
    T_wc_arkit: np.ndarray           # (N,4,4) the phone's own ARKit poses, OpenCV convention
    rgb: VideoFrames                 # lazy (N,H,W,3) uint8
    video_offset: int                # row = frame index + video_offset

    def __len__(self) -> int:
        return len(self.frame_idx)

    @property
    def rgb_hw(self) -> tuple[int, int]:
        return self.rgb.hw

    @property
    def depth_hw(self) -> tuple[int, int]:
        return tuple(self.depth.shape[1:3])


def load_stray(path: str | Path, frames: np.ndarray | None = None,
               video_offset: int | str = "auto", name: str | None = None) -> Capture:
    """Load a Stray Scanner folder; ``frames`` selects global frame indices (default all).

    Only the selected frames' depth and confidence PNGs are read, so loading one segment
    of a long recording is fast. RGB stays lazy.

    ``video_offset="auto"`` uses 1 when the video decodes exactly one frame fewer than
    there are odometry rows (the dropped first frame of iPhone exports, see the module
    docstring) and 0 otherwise; pass an integer to force it.
    """
    root = Path(path)
    if not root.is_dir():
        raise FileNotFoundError(f"capture folder not found: {root}")
    odo = read_odometry(root / "odometry.csv")
    n_rows = len(odo["timestamp"])
    depth_files = {int(p.stem): p for p in (root / "depth").glob("*.png") if p.stem.isdigit()}
    if not depth_files:
        raise FileNotFoundError(f"no depth/*.png in {root}")
    n_video, H, W = count_video_frames(root / "rgb.mp4")

    offset = int(n_rows - n_video == 1) if video_offset == "auto" else int(video_offset)
    rows = np.array([r for r in range(n_rows) if int(odo["frame"][r]) in depth_files],
                    dtype=np.int64)
    rows = rows[(rows - offset >= 0) & (rows - offset < n_video)]  # rows that have a video frame
    if not (n_rows - offset == len(depth_files) - offset == n_video == len(rows)):
        warnings.warn(f"[stray] frame-count mismatch in {root.name}: video={n_video}, "
                      f"depth={len(depth_files)}, odometry={n_rows}, video_offset={offset}; "
                      f"using {len(rows)} paired frames")
    all_frames = rows - offset
    if frames is None:
        frames = all_frames
    frames = np.asarray(frames, dtype=np.int64)
    position = {int(f): k for k, f in enumerate(all_frames)}
    missing = [int(f) for f in frames if int(f) not in position]
    if missing:
        raise IndexError(f"{root.name}: {len(missing)} requested frames are not in the capture "
                         f"(first {missing[:5]}, capture has {len(all_frames)} frames)")
    keep = rows[[position[int(f)] for f in frames]]

    if odo["K"] is not None:
        K_rgb = odo["K"][keep].astype(np.float64)
    else:
        K_last = np.loadtxt(root / "camera_matrix.csv", delimiter=",").reshape(3, 3)
        K_rgb = np.repeat(K_last[None], len(keep), axis=0)

    first = cv2.imread(str(depth_files[int(odo["frame"][keep[0]])]), cv2.IMREAD_UNCHANGED)
    h, w = first.shape[:2]
    depth = np.zeros((len(keep), h, w), np.float32)
    conf_dir = root / "confidence"
    conf = np.zeros((len(keep), h, w), np.uint8) if conf_dir.is_dir() else None
    for k, r in enumerate(keep):
        number = int(odo["frame"][r])
        depth[k] = cv2.imread(str(depth_files[number]), cv2.IMREAD_UNCHANGED).astype(np.float32) / 1000.0
        conf_file = conf_dir / f"{number:06d}.png"
        if conf is not None and conf_file.exists():
            conf[k] = cv2.imread(str(conf_file), cv2.IMREAD_UNCHANGED)

    return Capture(
        name=name or root.name,
        frame_idx=frames,
        timestamps=odo["timestamp"][keep].astype(np.float64),
        depth=depth,
        conf=conf,
        K_rgb=K_rgb,
        K_depth=scale_K(K_rgb, w / W, h / H),
        T_wc_arkit=odo["T_wc"][keep].copy(),
        rgb=VideoFrames(root / "rgb.mp4", keep - offset, (H, W)),
        video_offset=offset,
    )


# ------------------------------------------------------------------ cached artefacts
def load_model_depth(directory: str | Path, frame_idx: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """Model depth maps for the given global frames from a depth-source folder.

    The folder holds ``depth.npy`` (N,h,w) metres with 0 = invalid, ``K.npy`` (N,3,3) at
    that resolution and ``frame_idx.npy`` (N,). Returns ``(depth, K)``; ``depth`` stays a
    read-only memory map when the requested frames are a contiguous run, so nothing large
    is copied.
    """
    d = Path(directory)
    if not (d / "depth.npy").exists():
        raise FileNotFoundError(f"no depth.npy in {d}")
    depth = np.load(d / "depth.npy", mmap_mode="r")
    K = np.load(d / "K.npy")
    position = {int(f): k for k, f in enumerate(np.load(d / "frame_idx.npy"))}
    missing = [int(f) for f in frame_idx if int(f) not in position]
    if missing:
        raise KeyError(f"{d}: {len(missing)} requested frames missing (first {missing[:5]})")
    sel = np.array([position[int(f)] for f in frame_idx])
    if len(sel) and np.array_equal(sel, np.arange(sel[0], sel[0] + len(sel))):
        return depth[sel[0]:sel[0] + len(sel)], K[sel]
    return np.asarray(depth[sel]), K[sel]


@dataclass
class Reference:
    """A reference trajectory to compare against. None of these is ground truth."""

    name: str                # "arkit", "pi3x_k", "vggt", "mapanything_k", ...
    T_wc: np.ndarray         # (M,4,4)
    frame_idx: np.ndarray    # (M,) global frame indices (pseudo-GT is sampled, ~every 10th)
    metric: bool             # True if its translations are in metres
    kind: str                # "arkit" (the phone's own VIO) or "pseudo_gt" (a 3D model)
    # Factor that turns a length in this reference's frame into metres, and where it comes
    # from: "metric" (the reference is in metres, factor 1), "arkit_sim3" (Sim3 scale that
    # maps this reference onto the ARKit poses of the same frames) or "none" (no metric
    # poses available: factor 1, lengths stay in the reference's own units). None until
    # ``dtp.pipeline.set_metric_scales`` has filled it in.
    metric_scale: float | None = None
    metric_scale_source: str | None = None

    @property
    def translation_units(self) -> str:
        """What a length in this frame times ``metric_scale`` is measured in."""
        return "reference (non-metric)" if self.metric_scale_source == "none" else "metres"


def load_reference(path: str | Path, name: str | None = None) -> Reference:
    """Read one ``traj_*.npz`` reference (``T_wc``, ``frame_idx``, optional ``metric``)."""
    path = Path(path)
    stem = path.stem.removeprefix("traj_")
    with np.load(path, allow_pickle=False) as z:
        metric = bool(z["metric"]) if "metric" in z.files else True
        kind = "pseudo_gt" if stem.startswith("pgt_") else "arkit"
        return Reference(name or stem.removeprefix("pgt_"), z["T_wc"].astype(np.float64),
                         z["frame_idx"].astype(np.int64), metric, kind)


def list_pseudo_gt(capture: str, segment: str) -> dict[str, Path]:
    """``{name: path}`` of the pseudo-GT files present in the cache for one segment."""
    files = sorted(cache_dir(capture, segment).glob("traj_pgt_*.npz"))
    return {p.stem.removeprefix("traj_pgt_"): p for p in files}
