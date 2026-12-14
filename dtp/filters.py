"""Point filters (design question a): which track observations may be used for pose.

Each filter is an independent boolean mask over (frame, point): True = keep. They are
combined with AND, so any subset can be switched on. A relative pose between frames a
and b then uses the points that are kept in *both* frames.

    all_tracked        the floor every variant starts from ("all tracked points"): the
                       point has been started, its pixel is inside the depth image and
                       the depth sample there is valid. Without this there is no 3D point.
    visibility         the tracker's own visible flag (CoTracker3 online:
                       visibility * confidence > 0.6)
    track_confidence   raw tracker confidence above a threshold (0.6)
    depth_range        z_min < z < z_max (z_max = 4.5 m for cap01_14pro: LiDAR depth
                       beyond that is unreliable)
    lidar_confidence   ARKit confidence at the nearest depth pixel >= 2 (0 low, 2 high)
    edge_guard         distance from depth discontinuities, pixel scale: the four depth
                       pixels the sample was interpolated from agree within 5 %
                       ((max - min) <= 0.05 * min); otherwise the sample mixes foreground
                       and background
    edge_band          distance from depth discontinuities, wider: the depth range in the
                       5x5 window around the point is at most 0.10 m, i.e. the point is
                       not within 2 depth pixels of a step larger than 10 cm

``DEFAULT_FILTERS`` is the default pipeline setting: visibility, depth range, LiDAR
confidence and the edge guard (not the raw-confidence filter, not the wider band).
"""
from __future__ import annotations

import numpy as np

from .geometry import Lifted
from .tracks import Tracks

TRACK_CONF_MIN = 0.6
DEPTH_MAX = 4.5
LIDAR_CONF_MIN = 2
EDGE_TOL = 0.05
EDGE_BAND_M = 0.10

#: Filter specification understood by ``combine``; ``None`` / ``False`` switches a filter off.
DEFAULT_FILTERS = dict(
    visibility=True,          # tracker visible flag
    track_conf_min=None,      # raw tracker confidence > value
    depth_min=0.0,            # z > value (metres)
    depth_max=DEPTH_MAX,      # z < value (metres)
    lidar_conf_min=LIDAR_CONF_MIN,  # confidence >= value
    edge_tol=EDGE_TOL,        # relative spread of the interpolation neighbours <= value
    edge_band_m=None,         # 5x5 local depth range <= value (metres)
)

#: "All tracked points": every optional filter off.
NO_FILTERS = dict.fromkeys(DEFAULT_FILTERS)


def all_tracked(lifted: Lifted) -> np.ndarray:
    """Observations that have a 3D point at all (started, in the image, valid depth)."""
    return lifted.tracked & lifted.has_depth


def visibility(tracks: Tracks) -> np.ndarray:
    """The tracker's visible flag."""
    return tracks.vis.copy()


def track_confidence(tracks: Tracks, min_conf: float = TRACK_CONF_MIN) -> np.ndarray:
    """Raw tracker confidence strictly above ``min_conf``."""
    return tracks.conf > min_conf


def depth_range(lifted: Lifted, z_min: float | None = 0.0,
                z_max: float | None = DEPTH_MAX) -> np.ndarray:
    """``z_min < z < z_max`` (either bound may be None); False where there is no depth."""
    z = lifted.z
    with np.errstate(invalid="ignore"):
        mask = np.isfinite(z)
        if z_min is not None:
            mask &= z > z_min
        if z_max is not None:
            mask &= z < z_max
    return mask


def lidar_confidence(lifted: Lifted, min_conf: int = LIDAR_CONF_MIN) -> np.ndarray:
    """Depth confidence at the nearest pixel >= ``min_conf`` (all True without a map)."""
    return lifted.depth_conf >= min_conf


def edge_guard(lifted: Lifted, edge_tol: float = EDGE_TOL) -> np.ndarray:
    """The depth pixels behind the sample agree: ``(max - min) <= edge_tol * min``."""
    low = lifted.nb_min
    return (low > 0) & ((lifted.nb_max - low) <= edge_tol * np.maximum(low, 1e-12))


def edge_band(lifted: Lifted, band_m: float = EDGE_BAND_M) -> np.ndarray:
    """Not near a depth step: the 5x5 local depth range is at most ``band_m`` metres."""
    return ~(lifted.local_range > band_m)


def filter_masks(tracks: Tracks, lifted: Lifted, spec: dict | None = None) -> dict[str, np.ndarray]:
    """The individual masks switched on by ``spec`` (keys as in ``DEFAULT_FILTERS``).

    Always contains ``"all_tracked"``; the others appear only when enabled.
    """
    spec = {**DEFAULT_FILTERS, **(spec or {})}
    unknown = set(spec) - set(DEFAULT_FILTERS)
    if unknown:
        raise KeyError(f"unknown filter keys {sorted(unknown)}; valid: {sorted(DEFAULT_FILTERS)}")
    masks = {"all_tracked": all_tracked(lifted)}
    if spec["visibility"]:
        masks["visibility"] = visibility(tracks)
    if spec["track_conf_min"] is not None:
        masks["track_confidence"] = track_confidence(tracks, spec["track_conf_min"])
    if spec["depth_min"] is not None or spec["depth_max"] is not None:
        masks["depth_range"] = depth_range(lifted, spec["depth_min"], spec["depth_max"])
    if spec["lidar_conf_min"] is not None:
        masks["lidar_confidence"] = lidar_confidence(lifted, spec["lidar_conf_min"])
    if spec["edge_tol"] is not None:
        masks["edge_guard"] = edge_guard(lifted, spec["edge_tol"])
    if spec["edge_band_m"] is not None:
        masks["edge_band"] = edge_band(lifted, spec["edge_band_m"])
    return masks


def combine(tracks: Tracks, lifted: Lifted, spec: dict | None = None) -> np.ndarray:
    """(N,P) validity mask: ``all_tracked`` AND every filter enabled in ``spec``.

    ``spec`` overrides ``DEFAULT_FILTERS`` key by key; pass ``NO_FILTERS`` for
    "all tracked points".
    """
    masks = filter_masks(tracks, lifted, spec)
    valid = masks.pop("all_tracked").copy()
    for mask in masks.values():
        valid &= mask
    return valid


def kept_fractions(tracks: Tracks, lifted: Lifted, spec: dict | None = None) -> dict[str, float]:
    """Share of the "all tracked" observations each enabled filter keeps on its own,
    and that all of them keep together (``"combined"``)."""
    masks = filter_masks(tracks, lifted, spec)
    base = masks.pop("all_tracked")
    total = max(int(base.sum()), 1)
    out = {name: float((base & mask).sum() / total) for name, mask in masks.items()}
    out["combined"] = float(combine(tracks, lifted, spec).sum() / total)
    out["n_all_tracked"] = int(base.sum())
    return out
