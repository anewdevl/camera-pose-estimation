"""Pinhole geometry: intrinsics, back-projection, and lifting tracked pixels to 3D.

Lifting a track observation (frame i, point p) to a 3D point in camera i's frame:

1. the track pixel ``uv`` is at RGB resolution; map it to the depth image with the two
   intrinsics of the same camera (``map_uv``);
2. read the depth ``z`` there (``sample_depth``);
3. back-project: ``X = z * K_rgb^-1 [u, v, 1]`` (``unproject``).

**Depth sampling rule** (kept from the pipeline that produced the reference results):
depth is read with *bilinear* interpolation of the four surrounding depth pixels, and
the sample is invalid when any of the four is invalid (0). The LiDAR *confidence* is
read at the *nearest* depth pixel, because confidence is a label, not a quantity to
interpolate. ``sampling="nearest"`` reads depth at the nearest pixel instead.

``lift_tracks`` does this for every observation once and also records the measurements
the point filters need (neighbour spread, confidence, local depth range), so that every
filter variant uses exactly the same 3D points.
"""
from __future__ import annotations

from dataclasses import dataclass

import cv2
import numpy as np

from .tracks import Tracks

BAND_KERNEL = 5  # the "local depth range" window: 5x5 depth pixels = 2 pixels each side


def scale_K(K: np.ndarray, sx: float, sy: float | None = None) -> np.ndarray:
    """Intrinsics of an image resized by ``(sx, sy)``; ``K`` is (3,3) or (N,3,3).

    With pixel centres at integer coordinates, a resize maps ``c -> (c + 0.5) * s - 0.5``.
    """
    sy = sx if sy is None else sy
    K = np.array(K, dtype=np.float64, copy=True)
    K[..., 0, 0] *= sx
    K[..., 0, 1] *= sx
    K[..., 1, 1] *= sy
    K[..., 0, 2] = (K[..., 0, 2] + 0.5) * sx - 0.5
    K[..., 1, 2] = (K[..., 1, 2] + 0.5) * sy - 0.5
    return K


def map_uv(uv: np.ndarray, K_src: np.ndarray, K_dst: np.ndarray) -> np.ndarray:
    """Move pixels (P,2) between two images of the *same* camera with different K."""
    uv = np.asarray(uv, dtype=np.float64).reshape(-1, 2)
    A = K_dst @ np.linalg.inv(K_src)
    return uv @ A[:2, :2].T + A[:2, 2]


def unproject(uv: np.ndarray, z: np.ndarray, K: np.ndarray) -> np.ndarray:
    """Camera-frame points (P,3) for pixels ``uv`` (P,2) with depth ``z`` (P,) along +z."""
    uv = np.asarray(uv, dtype=np.float64).reshape(-1, 2)
    rays = np.concatenate([uv, np.ones((len(uv), 1))], axis=1) @ np.linalg.inv(K).T
    rays = rays / rays[:, 2:3]
    return rays * np.asarray(z, dtype=np.float64)[:, None]


def project(X: np.ndarray, K: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """Pixels (P,2) and depths (P,) of camera-frame points (P,3)."""
    X = np.asarray(X, dtype=np.float64).reshape(-1, 3)
    with np.errstate(divide="ignore", invalid="ignore"):
        xy = X[:, :2] / X[:, 2:3]
    return xy @ K[:2, :2].T + K[:2, 2], X[:, 2]


def backproject_depth(depth: np.ndarray, K: np.ndarray) -> np.ndarray:
    """All pixels of a depth map as camera-frame points (h*w, 3), row-major.

    Invalid pixels give ``z = 0``; mask with ``points[:, 2] > 0``.
    """
    h, w = depth.shape
    v, u = np.mgrid[0:h, 0:w]
    uv = np.stack([u.ravel(), v.ravel()], axis=1)
    return unproject(uv, np.asarray(depth, np.float64).ravel(), K)


def inside_image(uv: np.ndarray, hw: tuple[int, int]) -> np.ndarray:
    """True where a float pixel lies within the pixel-centre rectangle of an (h, w) image."""
    h, w = hw
    u, v = uv[:, 0], uv[:, 1]
    return np.isfinite(u) & np.isfinite(v) & (u >= 0) & (u <= w - 1) & (v >= 0) & (v <= h - 1)


def sample_nearest(image: np.ndarray, uv: np.ndarray) -> np.ndarray:
    """Values of ``image`` (h,w) at the pixel nearest to each ``uv`` (must be inside)."""
    pixel = np.rint(uv).astype(np.int64)
    return image[pixel[:, 1], pixel[:, 0]]


def _neighbours(depth: np.ndarray, uv: np.ndarray) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Bilinear value, and min / max of the four neighbours, for in-image ``uv`` (P,2)."""
    h, w = depth.shape
    u, v = uv[:, 0], uv[:, 1]
    u0 = np.clip(np.floor(u), 0, max(w - 2, 0)).astype(np.int64)
    v0 = np.clip(np.floor(v), 0, max(h - 2, 0)).astype(np.int64)
    du = (u - u0).astype(np.float32)
    dv = (v - v0).astype(np.float32)
    d00 = depth[v0, u0].astype(np.float32)
    d01 = depth[v0, u0 + 1].astype(np.float32)
    d10 = depth[v0 + 1, u0].astype(np.float32)
    d11 = depth[v0 + 1, u0 + 1].astype(np.float32)
    value = d00 * (1 - du) * (1 - dv) + d01 * du * (1 - dv) + d10 * (1 - du) * dv + d11 * du * dv
    four = np.stack([d00, d01, d10, d11], axis=1)
    return value, four.min(axis=1), four.max(axis=1)


def sample_depth(depth: np.ndarray, uv: np.ndarray, sampling: str = "bilinear") -> np.ndarray:
    """Depth (P,) float32 at float pixels ``uv`` (P,2) given at the depth map's resolution.

    ``"bilinear"``: interpolate the four neighbours, 0 if any of them is invalid.
    ``"nearest"``: the nearest pixel. Pixels outside the image return 0 (= invalid).
    """
    if sampling not in ("bilinear", "nearest"):
        raise ValueError("sampling must be 'bilinear' or 'nearest'")
    uv = np.asarray(uv, dtype=np.float64).reshape(-1, 2)
    out = np.zeros(len(uv), dtype=np.float32)
    ok = inside_image(uv, depth.shape)
    if sampling == "nearest":
        out[ok] = sample_nearest(depth, uv[ok])
    else:
        # Any invalid neighbour invalidates the sample: interpolating across a depth edge
        # would lift a point that lies on neither surface.
        value, low, _ = _neighbours(depth, uv[ok])
        out[ok] = np.where(low > 0, value, 0.0)
    return out


@dataclass
class Lifted:
    """Every track observation lifted to 3D, plus what the point filters look at.

    All arrays are (N frames, P points). Where ``has_depth`` is False the 3D point is NaN.
    """

    X: np.ndarray            # (N,P,3) float64 camera-frame point of each observation
    tracked: np.ndarray      # bool: at/after the query frame, finite pixel, inside the depth image
    has_depth: np.ndarray    # bool: tracked and the depth sample is valid (z > 0)
    nb_min: np.ndarray       # float32: smallest of the depth neighbours used for the sample
    nb_max: np.ndarray       # float32: largest of them
    depth_conf: np.ndarray   # uint8: confidence at the nearest pixel (2 where there is no map)
    local_range: np.ndarray  # float32: max - min depth in the 5x5 window at the nearest pixel
    has_conf_map: bool       # False when no confidence map was given (the filter is then a no-op)

    @property
    def z(self) -> np.ndarray:
        """Depth along the optical axis, (N,P), NaN where there is no valid depth."""
        return self.X[..., 2]


def lift_tracks(tracks: Tracks, depth: np.ndarray, K_depth: np.ndarray, K_rgb: np.ndarray,
                conf: np.ndarray | None = None, K_conf: np.ndarray | None = None,
                sampling: str = "bilinear") -> Lifted:
    """Lift every track observation to a 3D camera-frame point (see the module docstring).

    ``depth`` (N,h,w) metres with 0 = invalid and ``K_depth`` (N,3,3) may come from any
    depth source. ``conf`` (N,h',w') is an optional confidence map with its own
    ``K_conf`` (default ``K_depth``), so LiDAR confidence can be used with model depth.
    No filtering happens here; ``dtp.filters`` turns the result into validity masks.
    """
    n, p = tracks.n_frames, tracks.n_points
    if len(depth) != n or len(K_depth) != n or len(K_rgb) != n:
        raise ValueError("tracks, depth and intrinsics must cover the same frames")
    if sampling not in ("bilinear", "nearest"):
        raise ValueError("sampling must be 'bilinear' or 'nearest'")
    K_conf = K_depth if K_conf is None else K_conf
    out = Lifted(X=np.full((n, p, 3), np.nan), tracked=np.zeros((n, p), bool),
                 has_depth=np.zeros((n, p), bool), nb_min=np.zeros((n, p), np.float32),
                 nb_max=np.zeros((n, p), np.float32), depth_conf=np.full((n, p), 2, np.uint8),
                 local_range=np.zeros((n, p), np.float32), has_conf_map=conf is not None)
    started = np.arange(n)[:, None] >= tracks.query_frame[None, :]
    kernel = np.ones((BAND_KERNEL, BAND_KERNEL), np.uint8)
    for i in range(n):
        D = np.asarray(depth[i], dtype=np.float32)
        points = np.flatnonzero(started[i] & np.isfinite(tracks.uv[i]).all(axis=1))
        uv = tracks.uv[i, points].astype(np.float64)
        uv_d = map_uv(uv, K_rgb[i], K_depth[i])
        keep = inside_image(uv_d, D.shape)
        points, uv, uv_d = points[keep], uv[keep], uv_d[keep]
        out.tracked[i, points] = True

        if sampling == "bilinear":
            z, low, high = _neighbours(D, uv_d)
        else:
            z = low = high = sample_nearest(D, uv_d)
        X = unproject(uv, z, K_rgb[i])
        ok = (low > 0) & np.isfinite(X).all(axis=1) & (z > 0)
        out.X[i, points[ok]] = X[ok]
        out.has_depth[i, points] = ok
        out.nb_min[i, points], out.nb_max[i, points] = low, high
        out.local_range[i, points] = sample_nearest(cv2.dilate(D, kernel) - cv2.erode(D, kernel), uv_d)

        if conf is not None:
            uv_c = map_uv(uv, K_rgb[i], K_conf[i])
            inside = inside_image(uv_c, conf[i].shape)
            sampled = np.zeros(len(points), np.uint8)
            sampled[inside] = sample_nearest(conf[i], uv_c[inside])
            out.depth_conf[i, points] = sampled
    return out
