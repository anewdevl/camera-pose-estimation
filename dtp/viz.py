"""Software renderer for the demo videos (numpy + OpenCV, no GPU, no window).

Everything is drawn by hand so the demo runs anywhere the pipeline runs:

* surface points: square splats through a z-buffer, lit with a fixed light from their
  normals (``lambert``) and darkened in creases by eye-dome lighting, a screen-space
  trick that compares each pixel's depth with its neighbours;
* lines (trajectory, camera frustum, track tails): clipped at the near plane and drawn
  anti-aliased;
* track points: small discs, hidden when they are behind the reconstructed surface;
* 2D overlays: RGB inset, 2D track tails, title, legend, title card.

A virtual camera is an ordinary OpenCV pinhole camera (``ViewCamera``). The world has no
preferred axes here (the pipeline's world is simply the first camera frame), so every
view function takes the world ``up`` direction explicitly; ``scene_up`` explains where it
comes from. Nothing in this module knows the scene size: views are fitted to the points
they are given.

Colours are RGB tuples everywhere; frames are ``(H, W, 3)`` uint8 RGB.
"""
from __future__ import annotations

from dataclasses import dataclass

import cv2
import numpy as np

from .chaining import pair_list
from .solvers import solve_pair

COLORS = {
    "estimate": (255, 140, 30),    # orange: the estimated trajectory
    "arkit": (40, 200, 255),       # cyan: the phone's own odometry (reference)
    "pseudo_gt": (190, 120, 255),  # violet: a 3D model's poses (reference)
    "inlier": (70, 230, 110),      # green: points the solver kept
    "rejected": (255, 60, 90),     # red: points RANSAC rejected
    "text": (235, 235, 240),
    "muted": (160, 160, 170),
    "bg_top": (34, 36, 44),
    "bg_bottom": (14, 15, 19),
}
FONT = cv2.FONT_HERSHEY_DUPLEX
UNUSED, INLIER, REJECTED = 0, 1, 2   # labels of ``solver_point_labels``


# ------------------------------------------------------------------ world helpers
def _unit(v: np.ndarray) -> np.ndarray:
    return np.asarray(v, np.float64) / (np.linalg.norm(v) + 1e-12)


def scene_up(T_wc: np.ndarray, gravity_up: np.ndarray | None = None) -> np.ndarray:
    """Unit "up" direction of the scene in the trajectory's world frame, for display only.

    With ``gravity_up`` (the phone's measured up direction expressed in this world
    frame) that is used. Otherwise up is taken to be the average "top of the image"
    direction of the cameras (their -y axes), which is right to within the camera's
    average pitch when the phone is held level in landscape.
    """
    if gravity_up is not None and np.linalg.norm(gravity_up) > 1e-9:
        return _unit(gravity_up)
    return _unit(-np.asarray(T_wc)[:, :3, 1].mean(axis=0))


def scene_heading(T_wc: np.ndarray, up: np.ndarray) -> np.ndarray:
    """Unit horizontal direction the cameras look along on average (perpendicular to ``up``)."""
    T_wc = np.asarray(T_wc).reshape(-1, 4, 4)
    for axis in (T_wc[:, :3, 2].mean(axis=0), -T_wc[:, :3, 1].mean(axis=0), np.eye(3)[0], np.eye(3)[2]):
        flat = axis - (axis @ up) * up
        if np.linalg.norm(flat) > 0.15:
            return _unit(flat)
    raise ValueError("cannot find a horizontal heading")


def to_world(X_cam: np.ndarray, T_wc: np.ndarray) -> np.ndarray:
    """Camera-frame points (N,P,3) of N frames in the world, using poses (N,4,4). NaN stays NaN."""
    return np.einsum("nij,npj->npi", T_wc[:, :3, :3], X_cam) + T_wc[:, None, :3, 3]


# ------------------------------------------------------------------ virtual camera
@dataclass
class ViewCamera:
    """A pinhole camera looking at the scene: ``T_cw`` maps world points to its frame."""

    T_cw: np.ndarray
    K: np.ndarray
    width: int
    height: int
    near: float = 0.02

    def project(self, X_world: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        """Pixels (M,2) and depths (M,) of world points (M,3); pixels are NaN/inf behind the camera."""
        cam = np.asarray(X_world, np.float64).reshape(-1, 3) @ self.T_cw[:3, :3].T + self.T_cw[:3, 3]
        with np.errstate(divide="ignore", invalid="ignore"):
            uv = cam[:, :2] / cam[:, 2:3] * [self.K[0, 0], self.K[1, 1]] + self.K[:2, 2]
        return uv, cam[:, 2]


def look_at(eye: np.ndarray, target: np.ndarray, up: np.ndarray, width: int = 1280,
            height: int = 720, fov_x_deg: float = 55.0) -> ViewCamera:
    """Camera at ``eye`` whose image centre shows ``target``, with ``up`` towards the image top."""
    eye, target, up = (np.asarray(a, np.float64) for a in (eye, target, up))
    z = _unit(target - eye)
    x = np.cross(z, up)
    if np.linalg.norm(x) < 1e-6:          # looking straight along up: any side direction will do
        x = np.cross(z, np.roll(up, 1))
    x = _unit(x)
    y = np.cross(z, x)
    R_wc = np.stack([x, y, z], axis=1)
    T_cw = np.eye(4)
    T_cw[:3, :3] = R_wc.T
    T_cw[:3, 3] = -R_wc.T @ eye
    f = 0.5 * width / np.tan(np.deg2rad(fov_x_deg) / 2)
    K = np.array([[f, 0, (width - 1) / 2], [0, f, (height - 1) / 2], [0, 0, 1.0]])
    return ViewCamera(T_cw, K, int(width), int(height),
                      near=0.02 * float(np.linalg.norm(target - eye)))


class ViewPath:
    """Views of one scene from a fixed distance: the camera only swings sideways.

    The camera looks at the middle of the scene from behind and above the recorded
    cameras: its viewing direction is the average camera heading turned by ``azimuth``
    about ``up`` and tilted down by ``elevation_deg``. The distance is the smallest one
    at which the central ``percentile`` of ``points`` and every trajectory position stay
    inside a *safe area* of the frame for all azimuths up to ``max_azimuth_deg``, so the
    scene and the trajectory are in view for the whole video whatever their size.

    ``safe_areas`` lists rectangles ``(x0, y0, x1, y1)`` in fractions of the frame that
    are free of overlays (title, legend, inset). The one in which the scene comes out
    largest is used, and the scene is centred in it.
    """

    def __init__(self, points: np.ndarray, trajectory: np.ndarray, up: np.ndarray,
                 heading: np.ndarray, elevation_deg: float = 38.0, max_azimuth_deg: float = 50.0,
                 width: int = 1280, height: int = 720, fov_x_deg: float = 55.0,
                 safe_areas: tuple[tuple[float, float, float, float], ...] = ((0.04, 0.04, 0.96, 0.96),),
                 percentile: float = 96.0):
        self.up, self.heading = _unit(up), _unit(heading)
        self.side = np.cross(self.up, self.heading)
        self.elevation = np.deg2rad(elevation_deg)
        self.size, self.fov = (int(width), int(height)), fov_x_deg
        points = np.asarray(points, np.float64).reshape(-1, 3)
        trajectory = np.asarray(trajectory, np.float64).reshape(-1, 3)
        if len(points) > 30000:
            points = points[np.random.default_rng(0).choice(len(points), 30000, replace=False)]
        cloud = np.vstack([points, trajectory])
        low = np.minimum(np.percentile(cloud, 100 - percentile, axis=0), trajectory.min(axis=0))
        high = np.maximum(np.percentile(cloud, percentile, axis=0), trajectory.max(axis=0))
        self.centre = 0.5 * (low + high)
        self.distance, self.safe_area = np.inf, safe_areas[0]
        for area in safe_areas:
            needed = 0.0
            for azimuth in np.linspace(-max_azimuth_deg, max_azimuth_deg, 9):
                need_path = self._needed_distance(trajectory, azimuth, area).max()
                need_points = (np.percentile(self._needed_distance(points, azimuth, area), percentile)
                               if len(points) else 0.0)
                needed = max(needed, float(need_path), float(need_points))
            if needed < self.distance:
                self.distance, self.safe_area = needed, area

    def direction(self, azimuth_deg: float) -> np.ndarray:
        """Unit viewing direction (from the eye towards the scene) at an azimuth."""
        a = np.deg2rad(azimuth_deg)
        flat = np.cos(a) * self.heading + np.sin(a) * self.side
        return np.cos(self.elevation) * flat - np.sin(self.elevation) * self.up

    def _needed_distance(self, X: np.ndarray, azimuth_deg: float, area) -> np.ndarray:
        """Per point: the eye distance from the centre at which it just fits in ``area``."""
        cam = look_at(self.centre - self.direction(azimuth_deg), self.centre, self.up, *self.size, self.fov)
        q = (X - self.centre) @ cam.T_cw[:3, :3].T
        half_x = 0.5 * (area[2] - area[0]) * cam.width / cam.K[0, 0]
        half_y = 0.5 * (area[3] - area[1]) * cam.height / cam.K[1, 1]
        return np.maximum(np.abs(q[:, 0]) / half_x, np.abs(q[:, 1]) / half_y) - q[:, 2]

    def camera(self, azimuth_deg: float = 0.0, centred: bool = False) -> ViewCamera:
        """The view at an azimuth; ``centred`` puts the scene mid-frame instead of mid safe area."""
        d = self.direction(azimuth_deg)
        cam = look_at(self.centre - d * self.distance, self.centre, self.up, *self.size, self.fov)
        if not centred:
            x0, y0, x1, y1 = self.safe_area
            cam.K[0, 2] += (0.5 * (x0 + x1) - 0.5) * cam.width
            cam.K[1, 2] += (0.5 * (y0 + y1) - 0.5) * cam.height
        return cam


# ------------------------------------------------------------------ shading and geometry
def lambert(rgb: np.ndarray, normals: np.ndarray, light: np.ndarray, ambient: float = 0.5) -> np.ndarray:
    """Colours (M,3) uint8 lit by a distant light from direction ``light`` (surface to light)."""
    diffuse = np.clip(np.asarray(normals, np.float32) @ _unit(light).astype(np.float32), 0.0, 1.0)
    shade = ambient + (1.0 - ambient) * diffuse
    return np.clip(np.asarray(rgb, np.float32) * shade[:, None], 0, 255).astype(np.uint8)


def frustum_segments(T_wc: np.ndarray, K: np.ndarray, hw: tuple[int, int], depth: float
                     ) -> tuple[np.ndarray, np.ndarray]:
    """Line segments ``(A, B)`` (each (10,3), world) of a camera pyramid ``depth`` metres deep.

    Four edges from the optical centre, the image rectangle, and a small roof on the
    image's top edge that shows which way up the camera is.
    """
    h, w = hw
    corners = np.array([[0, 0, 1], [w - 1, 0, 1], [w - 1, h - 1, 1], [0, h - 1, 1]], np.float64)
    rays = corners @ np.linalg.inv(K).T * depth
    roof = 0.5 * (rays[0] + rays[1]) + [0.0, -0.3 * depth, 0.0]
    P = np.vstack([np.zeros(3), rays, roof]) @ T_wc[:3, :3].T + T_wc[:3, 3]
    a = [0, 0, 0, 0, 1, 2, 3, 4, 1, 2]
    b = [1, 2, 3, 4, 2, 3, 4, 1, 5, 5]
    return P[a], P[b]


def _clip_near(A: np.ndarray, B: np.ndarray, near: float) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Clip camera-frame segments to z >= near; returns the clipped ends and which survive."""
    za, zb = A[:, 2], B[:, 2]
    keep = (za >= near) | (zb >= near)
    A, B = A.copy(), B.copy()
    with np.errstate(divide="ignore", invalid="ignore"):
        crossing = A + ((near - za) / (zb - za))[:, None] * (B - A)
    cut_a, cut_b = keep & (za < near), keep & (zb < near)
    A[cut_a], B[cut_b] = crossing[cut_a], crossing[cut_b]
    return A, B, keep


# ------------------------------------------------------------------ renderer
class Renderer:
    """Draws one frame: ``begin(camera)``, then layers back to front, then read ``image``."""

    def __init__(self, width: int = 1280, height: int = 720, max_splat: int = 4,
                 edl_strength: float = 1.6):
        self.width, self.height = int(width), int(height)
        self.max_splat, self.edl_strength = int(max_splat), float(edl_strength)
        ramp = np.linspace(0, 1, self.height)[:, None, None]
        top, bottom = (np.array(COLORS[k], np.float32) for k in ("bg_top", "bg_bottom"))
        self.background = np.broadcast_to((1 - ramp) * top + ramp * bottom,
                                          (self.height, self.width, 3)).astype(np.uint8)
        self.image = self.background.copy()
        self.zbuffer = np.full((self.height, self.width), np.inf, np.float32)
        self.camera: ViewCamera | None = None

    def begin(self, camera: ViewCamera) -> None:
        if (camera.width, camera.height) != (self.width, self.height):
            raise ValueError("camera and renderer sizes differ")
        self.camera = camera
        self.image = self.background.copy()
        self.zbuffer = np.full((self.height, self.width), np.inf, np.float32)

    # ---------------------------------------------------------------- surface points
    def points(self, xyz: np.ndarray, rgb: np.ndarray, size_m: float) -> None:
        """Splat world points as squares about ``size_m`` metres wide, nearest one wins, then shade."""
        if len(xyz) == 0:
            return
        cam, W, H = self.camera, self.width, self.height
        uv, z = cam.project(xyz)
        ok = (z > cam.near) & (uv[:, 0] > -8) & (uv[:, 0] < W + 8) & (uv[:, 1] > -8) & (uv[:, 1] < H + 8)
        order = np.nonzero(ok)[0]
        order = order[np.argsort(-z[order])]                 # far to near: later writes are nearer
        u = np.rint(uv[order, 0]).astype(np.int64)
        v = np.rint(uv[order, 1]).astype(np.int64)
        z = z[order].astype(np.float32)
        colour = np.asarray(rgb)[order]
        half = np.clip(np.rint(0.5 * (1.4 * cam.K[0, 0] * size_m / z - 1)), 0, self.max_splat).astype(np.int64)
        zflat, iflat = self.zbuffer.reshape(-1), self.image.reshape(-1, 3)
        for r in range(int(half.max()) + 1 if len(half) else 0):
            big = half >= r                                   # points whose splat reaches ring r
            for dy in range(-r, r + 1):
                for dx in range(-r, r + 1):
                    if max(abs(dx), abs(dy)) != r:
                        continue
                    uu, vv = u[big] + dx, v[big] + dy
                    inside = (uu >= 0) & (uu < W) & (vv >= 0) & (vv < H)
                    pixel = vv[inside] * W + uu[inside]
                    zz = z[big][inside]
                    closer = zz < zflat[pixel]
                    zflat[pixel[closer]] = zz[closer]
                    iflat[pixel[closer]] = colour[big][inside][closer]
        self._eye_dome()

    def _eye_dome(self) -> None:
        """Darken pixels that lie behind their neighbours (log-depth differences in 8 directions)."""
        filled = np.isfinite(self.zbuffer)
        logz = np.where(filled, np.log2(np.maximum(self.zbuffer, 1e-6)), 0).astype(np.float32)
        far = np.where(filled, logz, 1e3).astype(np.float32)   # background counts as far away
        response = np.zeros_like(logz)
        for dx, dy in ((2, 0), (-2, 0), (0, 2), (0, -2), (1, 1), (-1, 1), (1, -1), (-1, -1)):
            neighbour = np.roll(np.roll(far, dy, axis=0), dx, axis=1)
            response += np.maximum(0.0, logz - neighbour - 0.02)
        shade = np.clip(np.exp(-self.edl_strength * response), 0.35, 1.0)
        image = self.image.astype(np.float32)
        image[filled] *= shade[filled, None]
        self.image = image.astype(np.uint8)

    def mute(self, keep: float = 0.45) -> None:
        """Turn the drawn surface grey and dim it, so that overlays stand out."""
        filled = np.isfinite(self.zbuffer)
        grey = self.image[filled].astype(np.float32).mean(axis=1, keepdims=True)
        self.image[filled] = (keep * grey + 12).astype(np.uint8)

    # ---------------------------------------------------------------- lines
    def segments(self, A: np.ndarray, B: np.ndarray, color, thickness: int = 2,
                 outline: bool = False) -> None:
        """Draw world segments ``A[i] -> B[i]`` (each (M,3)); NaN ends are skipped."""
        cam = self.camera
        A, B = np.asarray(A, np.float64).reshape(-1, 3), np.asarray(B, np.float64).reshape(-1, 3)
        ok = np.isfinite(A).all(axis=1) & np.isfinite(B).all(axis=1)
        R, t = cam.T_cw[:3, :3], cam.T_cw[:3, 3]
        Ac, Bc, keep = _clip_near(A[ok] @ R.T + t, B[ok] @ R.T + t, cam.near)
        if not keep.any():
            return
        focal, centre = np.array([cam.K[0, 0], cam.K[1, 1]]), cam.K[:2, 2]
        ends = np.concatenate([Ac[keep, :2] / Ac[keep, 2:3] * focal + centre,
                               Bc[keep, :2] / Bc[keep, 2:3] * focal + centre], axis=1)
        ends = ends[(np.abs(ends) < 1e5).all(axis=1)]
        lines = list(np.rint(ends * 16).astype(np.int32).reshape(-1, 2, 2))   # 1/16 pixel precision
        if outline:
            cv2.polylines(self.image, lines, False, (10, 10, 12), thickness + 2, cv2.LINE_AA, shift=4)
        cv2.polylines(self.image, lines, False, tuple(int(c) for c in color), thickness, cv2.LINE_AA, shift=4)

    def polyline(self, P: np.ndarray, color, thickness: int = 2, outline: bool = False) -> None:
        """Draw a connected world path (M,3)."""
        P = np.asarray(P, np.float64).reshape(-1, 3)
        if len(P) >= 2:
            self.segments(P[:-1], P[1:], color, thickness, outline)

    def frustum(self, T_wc: np.ndarray, K: np.ndarray, hw: tuple[int, int], depth: float,
                color, thickness: int = 2) -> None:
        """Draw a camera as a wire pyramid ``depth`` metres deep."""
        self.segments(*frustum_segments(T_wc, K, hw, depth), color, thickness, outline=True)

    def dots(self, X: np.ndarray, color, radius: int = 3) -> None:
        """Small discs at world points (M,3), no depth test (for sparse reference samples)."""
        uv, z = self.camera.project(X)
        for (u, v), depth in zip(uv, z):
            if depth > self.camera.near and abs(u) < 1e5 and abs(v) < 1e5:
                cv2.circle(self.image, (int(round(u)), int(round(v))), radius,
                           tuple(int(c) for c in color), -1, cv2.LINE_AA)

    # ---------------------------------------------------------------- 3D tracks
    def tracks(self, tails: np.ndarray, colors: np.ndarray, radius: int = 2,
               depth_slack: float = 0.05) -> np.ndarray:
        """Draw tracked 3D points with their recent paths; returns which points were drawn.

        ``tails`` (L,P,3) are the world positions of P points over the last L frames,
        oldest first, NaN where a point has no position; ``colors`` (P,3). The last row
        is drawn as a disc when it is not hidden behind the surface in the z-buffer (a
        relative ``depth_slack`` is allowed); older rows are joined into fading lines.
        """
        tails = np.asarray(tails, np.float64)
        colors = np.asarray(colors)
        uv, z = self.camera.project(tails[-1])
        with np.errstate(invalid="ignore"):
            inside = (np.isfinite(uv).all(axis=1) & (z > self.camera.near) & (uv[:, 0] >= 0)
                      & (uv[:, 0] <= self.width - 1) & (uv[:, 1] >= 0) & (uv[:, 1] <= self.height - 1))
        ui = np.rint(np.where(inside, uv[:, 0], 0)).astype(np.int64)
        vi = np.rint(np.where(inside, uv[:, 1], 0)).astype(np.int64)
        visible = inside & (z <= self.zbuffer[vi, ui] * (1 + depth_slack))
        for j in range(len(tails) - 1):
            fade = 0.4 + 0.6 * (j + 1) / (len(tails) - 1)
            for colour in np.unique(colors[visible], axis=0):
                group = visible & (colors == colour).all(axis=1)
                self.segments(tails[j, group], tails[j + 1, group], colour * fade, 1)
        for k in np.nonzero(visible)[0][np.argsort(-z[visible])]:
            centre = (int(ui[k]), int(vi[k]))
            cv2.circle(self.image, centre, radius + 1, (10, 10, 12), -1, cv2.LINE_AA)
            cv2.circle(self.image, centre, radius, tuple(int(c) for c in colors[k]), -1, cv2.LINE_AA)
        return visible

    # ---------------------------------------------------------------- 2D overlays
    def text(self, string: str, origin: tuple[int, int], scale: float = 0.6, color=COLORS["text"]) -> None:
        cv2.putText(self.image, string, origin, FONT, scale, tuple(int(c) for c in color), 1, cv2.LINE_AA)

    def panel(self, x0: int, y0: int, x1: int, y1: int, alpha: float = 0.6) -> None:
        """Darken a rectangle so that text on it stays readable."""
        x0, y0, x1, y1 = max(x0, 0), max(y0, 0), min(x1, self.width), min(y1, self.height)
        region = self.image[y0:y1, x0:x1]
        region[:] = (region.astype(np.float32) * (1 - alpha) + 8 * alpha).astype(np.uint8)

    def title(self, title: str, subtitle: str = "") -> None:
        """Title (and smaller subtitle) in the top-left corner."""
        width = max(cv2.getTextSize(title, FONT, 0.8, 1)[0][0], cv2.getTextSize(subtitle, FONT, 0.5, 1)[0][0])
        self.panel(0, 0, width + 32, 74 if subtitle else 48)
        self.text(title, (16, 33), 0.8)
        if subtitle:
            self.text(subtitle, (16, 60), 0.5, COLORS["muted"])

    def legend(self, items: list[tuple[str, tuple, str]], status: str = "") -> None:
        """Bottom-left legend. ``items`` are ``(label, colour, kind)``, kind "line", "thin" or "dot"."""
        line_h = 25
        rows = len(items) + (1 if status else 0)
        width = max([cv2.getTextSize(label, FONT, 0.5, 1)[0][0] + 62 for label, _, _ in items]
                    + [cv2.getTextSize(status, FONT, 0.45, 1)[0][0] + 14]) + 18
        top = self.height - 14 - rows * line_h
        self.panel(0, top - 10, width, self.height)
        for k, (label, colour, kind) in enumerate(items):
            y = top + k * line_h + 9
            colour = tuple(int(c) for c in colour)
            if kind == "dot":
                for x in (20, 34, 48):
                    cv2.circle(self.image, (x, y), 4, colour, -1, cv2.LINE_AA)
            else:
                cv2.line(self.image, (16, y), (52, y), colour, 3 if kind == "line" else 1, cv2.LINE_AA)
            self.text(label, (62, y + 5), 0.5)
        if status:
            self.text(status, (16, top + len(items) * line_h + 13), 0.45, COLORS["muted"])

    def inset(self, picture: np.ndarray, margin: int = 16, label: str = "") -> None:
        """Paste a picture (h,w,3) in the top-right corner with a border and a label."""
        h, w = picture.shape[:2]
        x0, y0 = self.width - w - margin, margin
        cv2.rectangle(self.image, (x0 - 2, y0 - 2), (x0 + w + 1, y0 + h + 1), COLORS["text"], 2)
        self.image[y0:y0 + h, x0:x0 + w] = picture
        if label:
            width = cv2.getTextSize(label, FONT, 0.45, 1)[0][0]
            self.panel(x0, y0 + h - 24, x0 + width + 16, y0 + h)
            self.text(label, (x0 + 8, y0 + h - 8), 0.45)


def draw_tracks_2d(picture: np.ndarray, uv_tails: np.ndarray, colors: np.ndarray,
                   scale: float = 1.0, radius: int = 2) -> np.ndarray:
    """Draw 2D tracks on a copy of ``picture``: a dot at the newest position and a tail behind it.

    ``uv_tails`` (L,P,2) are pixel positions over the last L frames, oldest first, NaN
    where unknown, in the coordinates of the original image; ``scale`` converts them to
    ``picture`` pixels (picture width / original width).
    """
    out = np.ascontiguousarray(picture).copy()
    pts = np.asarray(uv_tails, np.float64) * scale
    for p in range(pts.shape[1]):
        if not np.isfinite(pts[-1, p]).all():
            continue
        colour = tuple(int(c) for c in colors[p])
        path = pts[:, p]
        path = path[np.isfinite(path).all(axis=1)]
        if len(path) >= 2:
            cv2.polylines(out, [np.rint(path * 16).astype(np.int32)], False, colour, 1, cv2.LINE_AA, shift=4)
        cv2.circle(out, (int(round(path[-1, 0])), int(round(path[-1, 1]))), radius, colour, -1, cv2.LINE_AA)
    return out


def title_card(lines: list[tuple[str, float, tuple]], width: int = 1280, height: int = 720) -> np.ndarray:
    """A text frame. ``lines`` are ``(text, font scale, colour)``; an empty text is a half-line gap."""
    card = Renderer(width, height)
    total = sum(int(46 * s) if text else 14 for text, s, _ in lines)
    y = max((height - total) // 2, 20)
    for text, scale, colour in lines:
        if not text:
            y += 14
            continue
        y += int(46 * scale)
        card.text(text, (64, y), scale, colour)
    return card.image


# ------------------------------------------------------------------ which points the solver used
def solver_point_labels(X: np.ndarray, valid: np.ndarray, chaining: dict, solver: dict) -> np.ndarray:
    """For every frame and point: was it used to solve that frame's pose, and did RANSAC keep it?

    The pipeline keeps only inlier counts, so the pairs are solved again here, exactly
    as ``dtp.chaining.chain`` does (same pairs, same shared points, same seed), which
    gives the same inlier sets. ``X`` (N,P,3) and ``valid`` (N,P) are ``Result.lifted.X``
    and ``Result.valid``; ``chaining`` and ``solver`` are those blocks of the config.

    Returns labels (N,P) int8: ``UNUSED`` (not shared by the frame's pair, or the pair
    failed), ``INLIER`` or ``REJECTED``. Row b describes pair (a, b) of frame b; row 0,
    which has no pair of its own, repeats the labels of the first pair.
    """
    X, valid = np.asarray(X, np.float64), np.asarray(valid, bool)
    labels = np.zeros(valid.shape, np.int8)
    finite = np.isfinite(X).all(axis=2)
    for a, b in pair_list(len(X), chaining["mode"], chaining["kf_step"], chaining["step"]):
        shared = valid[a] & valid[b] & finite[a] & finite[b]
        if shared.sum() < max(3, solver.get("min_inliers", 6)):
            continue
        try:
            _, inliers = solve_pair(X[a, shared], X[b, shared], **solver)
        except (ValueError, RuntimeError, np.linalg.LinAlgError):
            continue
        labels[b, shared] = np.where(inliers, INLIER, REJECTED)
    if len(labels) > 1:
        labels[0] = labels[1]
    return labels
