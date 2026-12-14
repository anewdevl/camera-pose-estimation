"""Depth-map fusion with known poses: a small sparse TSDF volume in plain numpy.

The idea (Curless and Levoy 1996, as used by KinectFusion): space is cut into cubes
("voxels") of side ``voxel``. Every voxel near a surface stores a *truncated signed
distance* to that surface, +1 in free space in front of it, 0 on it, -1 just behind it,
measured along the camera's viewing direction and divided by the truncation distance
``trunc``. Each depth map gives one noisy measurement of that distance for the voxels it
sees; fusion is simply the running average of those measurements. The surface is where
the averaged distance changes sign. Averaging many frames removes depth noise, and a
wrong camera pose shows up honestly as a doubled or smeared surface.

Only voxels within ``trunc`` of some measured surface are stored (a sorted array of
integer voxel keys, looked up with binary search), so memory grows with the surface
area, not with the volume of the room. The volume is incremental: call ``integrate``
once per frame and ``surface`` whenever the current reconstruction is wanted.

One frame is integrated in two steps:

1. *Which voxels?* Every valid depth pixel is back-projected, and points are placed
   along its ray from ``trunc`` in front of the surface to ``trunc`` behind it, half a
   voxel apart. The voxels containing those points are the candidates. A distant
   pixel covers more than one voxel, so it sends up to 4 x 4 rays spread over its
   area; otherwise far surfaces would come out with holes.
2. *What distance?* Each candidate voxel centre is projected into the depth map. With
   ``d`` the depth at that pixel and ``z`` the depth of the voxel centre, the signed
   distance is ``d - z``. Voxels more than ``trunc`` behind the surface are hidden and
   left alone; the others are averaged in with weight 1.

Scene scale is not hard-coded: ``auto_voxel_size`` derives the voxel from the depth the
camera actually sees (see its docstring for the rule).

Conventions: metres, OpenCV camera frame, ``T_wc`` camera-to-world, K at the resolution
of the depth map it is paired with.
"""
from __future__ import annotations

import cv2
import numpy as np


VOXEL_PER_PIXEL = 1.5          # voxel side = this many depth-pixel footprints at the median depth
VOXEL_LIMITS = (0.003, 0.05)   # metres
TRUNC_VOXELS = 4.0             # truncation distance in voxels ...
TRUNC_MIN = 0.02               # ... but never below the LiDAR noise level (metres)
MAX_RAYS_PER_SIDE = 4          # a far pixel is covered by at most 4 x 4 rays
_OFFSET = 1 << 20              # voxel indices are stored as index + _OFFSET in 21 bits each
_AXIS_STEP = (1 << 42, 1 << 21, 1)   # key increment of one voxel along x, y, z


def clean_depth(depth: np.ndarray, conf: np.ndarray | None = None, min_conf: int = 2,
                max_depth: float = 4.5, min_depth: float = 0.0, edge_tol: float | None = 0.05,
                edge_px: int = 2) -> np.ndarray:
    """A copy of a depth map (h,w) with unreliable pixels set to 0.

    The masks are the dense versions of the pipeline's default point filters: depth
    inside ``(min_depth, max_depth)``, LiDAR confidence at least ``min_conf`` (skipped
    when ``conf`` is None), and not on a depth discontinuity. A pixel counts as a
    discontinuity when the valid depths in its 3x3 neighbourhood differ by more than
    ``edge_tol`` times its own depth; that mask is grown to a radius of ``edge_px``
    pixels, because LiDAR depth is smeared across object borders ("flying pixels").
    ``edge_tol=None`` switches the edge mask off.
    """
    raw = np.asarray(depth, dtype=np.float32)
    seen = np.isfinite(raw) & (raw > 0)
    bad = ~seen | (raw <= min_depth) | (raw >= max_depth)
    if conf is not None and min_conf > 0:
        bad |= np.asarray(conf) < min_conf
    if edge_tol is not None:
        kernel = np.ones((3, 3), np.uint8)
        highest = cv2.dilate(np.where(seen, raw, 0.0).astype(np.float32), kernel)
        lowest = cv2.erode(np.where(seen, raw, np.inf).astype(np.float32), kernel)
        edge = seen & ((highest - lowest) > edge_tol * raw)
        if edge_px > 1:
            size = 2 * edge_px - 1
            edge = cv2.dilate(edge.astype(np.uint8), np.ones((size, size), np.uint8)) > 0
        bad |= edge
    out = np.where(bad, 0.0, raw).astype(np.float32)
    return out


def auto_voxel_size(valid_depths: np.ndarray, focal_px: float) -> float:
    """Voxel side (metres) for a scene, from a sample of valid depth values.

    Rule: one depth pixel covers ``z / focal_px`` metres on a surface at depth ``z``.
    The voxel is ``VOXEL_PER_PIXEL`` (1.5) such footprints at the *median* depth,
    rounded to a millimetre and kept inside ``VOXEL_LIMITS`` (3 mm to 5 cm). For a room
    seen from 1.2 m with the iPhone LiDAR map (focal length about 180 px) this gives
    1 cm; for a table top at 0.5 m it gives 4 mm. Much finer voxels would only store
    depth noise and leave holes between the rays of distant pixels; much coarser ones
    would blur what the sensor resolves.
    """
    depths = np.asarray(valid_depths, dtype=np.float64)
    depths = depths[np.isfinite(depths) & (depths > 0)]
    if depths.size == 0:
        raise ValueError("no valid depth values to derive a voxel size from")
    voxel = VOXEL_PER_PIXEL * float(np.median(depths)) / float(focal_px)
    return float(np.clip(round(voxel, 3), *VOXEL_LIMITS))


def _keys(ijk: np.ndarray) -> np.ndarray:
    """Pack integer voxel indices (M,3) into one sortable int64 per voxel."""
    q = ijk.astype(np.int64) + _OFFSET
    return (q[:, 0] << 42) | (q[:, 1] << 21) | q[:, 2]


def _indices(keys: np.ndarray) -> np.ndarray:
    """Inverse of ``_keys``: (M,3) integer voxel indices."""
    mask = (1 << 21) - 1
    return np.stack([keys >> 42, (keys >> 21) & mask, keys & mask], axis=1) - _OFFSET


class TSDFVolume:
    """Sparse truncated-signed-distance volume that grows one depth map at a time.

    ``voxel`` is the voxel side and ``trunc`` the truncation distance, both in metres
    (``trunc`` defaults to ``max(4 voxels, 2 cm)``). ``max_weight`` caps the per-voxel
    weight so that late frames still move the average.
    """

    def __init__(self, voxel: float, trunc: float | None = None, max_weight: float = 64.0):
        if voxel <= 0:
            raise ValueError("voxel must be positive")
        self.voxel = float(voxel)
        self.trunc = float(trunc) if trunc is not None else max(TRUNC_VOXELS * self.voxel, TRUNC_MIN)
        self.max_weight = float(max_weight)
        self.keys = np.zeros(0, np.int64)          # sorted voxel keys
        self.tsdf = np.zeros(0, np.float32)        # averaged distance / trunc, in [-1, 1]
        self.weight = np.zeros(0, np.float32)      # number of measurements (capped)
        self.rgb = np.zeros((0, 3), np.float32)    # averaged colour, 0..255
        self.rgb_weight = np.zeros(0, np.float32)
        self.n_integrated = 0

    def __len__(self) -> int:
        return len(self.keys)

    # ------------------------------------------------------------------ integrate
    def _candidates(self, depth: np.ndarray, K: np.ndarray, T_wc: np.ndarray) -> np.ndarray:
        """Sorted unique keys of the voxels within ``trunc`` of the surface seen in ``depth``."""
        v, u = np.nonzero(depth > 0)
        z = depth[v, u].astype(np.float64)
        steps = np.arange(-self.trunc, self.trunc + 1e-9, 0.5 * self.voxel)
        rays_per_side = np.clip(np.ceil(z / (K[0, 0] * self.voxel)), 1, MAX_RAYS_PER_SIDE).astype(int)
        keys = []
        for k in np.unique(rays_per_side):
            pick = rays_per_side == k
            offsets = (np.arange(k) + 0.5) / k - 0.5           # sub-pixel positions across one pixel
            du, dv = (grid.ravel() for grid in np.meshgrid(offsets, offsets))
            uu = (u[pick, None] + du[None, :]).ravel()
            vv = (v[pick, None] + dv[None, :]).ravel()
            zz = np.repeat(z[pick], k * k)
            along = np.clip(zz[:, None] + steps[None, :], 1e-3, None)          # (rays, S) depths
            cam = np.stack([(uu[:, None] - K[0, 2]) / K[0, 0] * along,
                            (vv[:, None] - K[1, 2]) / K[1, 1] * along, along], axis=-1).reshape(-1, 3)
            world = cam @ T_wc[:3, :3].T + T_wc[:3, 3]
            keys.append(np.unique(_keys(np.floor(world / self.voxel))))
        return np.unique(np.concatenate(keys))

    def _rows(self, keys: np.ndarray) -> np.ndarray:
        """Row of each key in the tables, creating empty rows for keys not stored yet."""
        pos = np.searchsorted(self.keys, keys)
        found = pos < len(self.keys)
        found[found] = self.keys[pos[found]] == keys[found]
        if not found.all():
            at = pos[~found]
            self.keys = np.insert(self.keys, at, keys[~found])
            self.tsdf = np.insert(self.tsdf, at, 0.0)
            self.weight = np.insert(self.weight, at, 0.0)
            self.rgb = np.insert(self.rgb, at, 0.0, axis=0)
            self.rgb_weight = np.insert(self.rgb_weight, at, 0.0)
            pos = np.searchsorted(self.keys, keys)
        return pos

    def integrate(self, depth: np.ndarray, K: np.ndarray, T_wc: np.ndarray,
                  rgb: np.ndarray | None = None) -> None:
        """Fuse one depth map (h,w; metres, 0 = invalid) taken from pose ``T_wc``.

        ``depth`` should already be masked (``clean_depth``). ``rgb`` (h,w,3) uint8, at
        the depth map's resolution, colours the voxels close to the surface.
        """
        depth = np.asarray(depth, dtype=np.float32)
        K, T_wc = np.asarray(K, np.float64), np.asarray(T_wc, np.float64)
        self.n_integrated += 1
        if not (depth > 0).any():
            return
        keys = self._candidates(depth, K, T_wc)
        centres = (_indices(keys) + 0.5) * self.voxel
        cam = (centres - T_wc[:3, 3]) @ T_wc[:3, :3]
        z = cam[:, 2]
        h, w = depth.shape
        with np.errstate(divide="ignore", invalid="ignore"):
            u = np.rint(K[0, 0] * cam[:, 0] / z + K[0, 2])
            v = np.rint(K[1, 1] * cam[:, 1] / z + K[1, 2])
        inside = (z > 0) & (u >= 0) & (u < w) & (v >= 0) & (v < h)
        ui, vi = u[inside].astype(np.int64), v[inside].astype(np.int64)
        measured = depth[vi, ui]
        sdf = measured - z[inside]
        seen = (measured > 0) & (sdf >= -self.trunc)
        if not seen.any():
            return
        rows = self._rows(keys[inside][seen])
        value = np.minimum(sdf[seen] / self.trunc, 1.0).astype(np.float32)
        old = self.weight[rows]
        self.tsdf[rows] = (self.tsdf[rows] * old + value) / (old + 1.0)
        self.weight[rows] = np.minimum(old + 1.0, self.max_weight)
        if rgb is not None:
            near = value < 1.0
            rows_c = rows[near]
            colour = np.asarray(rgb)[vi[seen][near], ui[seen][near]].astype(np.float32)
            old_c = self.rgb_weight[rows_c][:, None]
            self.rgb[rows_c] = (self.rgb[rows_c] * old_c + colour) / (old_c + 1.0)
            self.rgb_weight[rows_c] = np.minimum(old_c[:, 0] + 1.0, self.max_weight)

    # ------------------------------------------------------------------ extract
    def surface(self, min_weight: float = 1.0) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        """The current surface as oriented points: ``(xyz (M,3), rgb (M,3) uint8, normals (M,3))``.

        For every pair of neighbouring voxels (along x, y or z) whose distances have
        opposite signs, the surface crosses the line between their centres; the crossing
        point is found by linear interpolation. Both voxels must have been measured at
        least ``min_weight`` times and lie inside the truncation band, which keeps out
        single-frame noise and the border between free and never-seen space. The normal
        is the gradient of the distance field (it points out of the surface, towards
        where the camera was). Voxels without a colour come out mid-grey.
        """
        if len(self.keys) == 0:
            empty = np.zeros((0, 3), np.float32)
            return empty, np.zeros((0, 3), np.uint8), empty
        usable = (self.weight >= min_weight) & (np.abs(self.tsdf) < 1.0)
        base = np.nonzero(usable)[0]
        t0 = self.tsdf[base]
        centres = (_indices(self.keys[base]) + 0.5) * self.voxel
        gradient = np.zeros((len(base), 3), np.float32)
        crossings = []
        for axis in range(3):
            pos = np.searchsorted(self.keys, self.keys[base] + _AXIS_STEP[axis])
            pos = np.minimum(pos, len(self.keys) - 1)
            exists = (self.keys[pos] == self.keys[base] + _AXIS_STEP[axis]) & usable[pos]
            t1 = self.tsdf[pos]
            gradient[exists, axis] = (t1 - t0)[exists]
            crossings.append((exists & (t0 * t1 < 0), pos, t1))
        gradient /= np.linalg.norm(gradient, axis=1, keepdims=True) + 1e-12
        grey = np.full(3, 128.0, np.float32)
        xyz, rgb, normals = [], [], []
        for axis, (cross, pos, t1) in enumerate(crossings):
            frac = (t0[cross] / (t0[cross] - t1[cross])).astype(np.float64)
            point = centres[cross].copy()
            point[:, axis] += frac * self.voxel
            a, b = base[cross], pos[cross]
            wa = self.rgb_weight[a] * (1.0 - frac)
            wb = self.rgb_weight[b] * frac
            total = (wa + wb)[:, None]
            colour = np.where(total > 0, (self.rgb[a] * wa[:, None] + self.rgb[b] * wb[:, None])
                              / np.maximum(total, 1e-9), grey)
            xyz.append(point)
            rgb.append(colour)
            normals.append(gradient[cross])
        return (np.concatenate(xyz).astype(np.float32),
                np.clip(np.concatenate(rgb), 0, 255).astype(np.uint8),
                np.concatenate(normals).astype(np.float32))
