"""Depth fusion and the demo renderer, on synthetic scenes with exact poses."""
from __future__ import annotations

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from dtp import fusion, viz
from dtp.chaining import chain

from helpers import smooth_trajectory, world_to_camera

HW = (96, 128)
K = np.array([[100.0, 0.0, 63.5], [0.0, 100.0, 47.5], [0.0, 0.0, 1.0]])
WALL_Z = 2.0
BOX = (np.array([-0.3, -0.2, 1.4]), np.array([0.3, 0.2, 1.7]))   # axis-aligned box in front of the wall


def camera_poses(n: int = 12) -> np.ndarray:
    """Cameras looking roughly along world +z, moving sideways and turning a little."""
    T = np.repeat(np.eye(4)[None], n, axis=0)
    s = np.linspace(-1.0, 1.0, n)
    T[:, :3, :3] = Rotation.from_euler("yx", np.stack([8.0 * s, 4.0 * s ** 2], axis=1), degrees=True).as_matrix()
    T[:, :3, 3] = np.stack([0.25 * s, 0.05 * s, 0.1 * s ** 2], axis=1)
    return T


def render_depth(T_wc: np.ndarray, with_box: bool) -> np.ndarray:
    """Exact z-depth map of the wall (and the box) seen from pose ``T_wc``."""
    v, u = np.mgrid[0:HW[0], 0:HW[1]]
    rays_cam = np.stack([(u - K[0, 2]) / K[0, 0], (v - K[1, 2]) / K[1, 1], np.ones(HW)], axis=-1)
    rays = rays_cam @ T_wc[:3, :3].T                      # world direction per unit of camera z
    origin = T_wc[:3, 3]
    depth = (WALL_Z - origin[2]) / rays[..., 2]           # ray parameter = camera z
    if with_box:
        with np.errstate(divide="ignore"):
            t_low = (BOX[0] - origin) / rays
            t_high = (BOX[1] - origin) / rays
        enter = np.minimum(t_low, t_high).max(axis=-1)
        leave = np.maximum(t_low, t_high).min(axis=-1)
        hit = (enter < leave) & (enter > 0)
        depth = np.where(hit, enter, depth)
    return depth.astype(np.float32)


def distance_to_scene(X: np.ndarray, with_box: bool) -> np.ndarray:
    """Distance of world points to the nearest true surface (wall plane or box faces)."""
    d = np.abs(X[:, 2] - WALL_Z)
    if with_box:
        outside = np.maximum(np.maximum(BOX[0] - X, X - BOX[1]), 0.0)
        inside = np.minimum(X - BOX[0], BOX[1] - X).min(axis=1)
        d_box = np.where(inside > 0, inside, np.linalg.norm(outside, axis=1))
        d = np.minimum(d, d_box)
    return d


def fuse(with_box: bool, voxel: float = 0.02, colour=(200, 120, 40)) -> fusion.TSDFVolume:
    volume = fusion.TSDFVolume(voxel)
    rgb = np.broadcast_to(np.array(colour, np.uint8), HW + (3,))
    for T_wc in camera_poses():
        depth = fusion.clean_depth(render_depth(T_wc, with_box), max_depth=4.5)
        volume.integrate(depth, K, T_wc, rgb)
    return volume


# ------------------------------------------------------------------ fusion
def test_plane_is_reconstructed_with_exact_poses():
    volume = fuse(with_box=False)
    xyz, rgb, normals = volume.surface(min_weight=2)
    assert len(xyz) > 5000
    error = np.abs(xyz[:, 2] - WALL_Z)
    assert np.median(error) < 0.002 and error.max() < 0.01      # voxel is 0.02
    assert np.all(normals[:, 2] < -0.95)                         # normals face the cameras
    assert np.abs(rgb.astype(int) - [200, 120, 40]).max() <= 1
    # the reconstruction covers what the cameras saw, not just a patch
    assert np.ptp(xyz[:, 0]) > 2.0 and np.ptp(xyz[:, 1]) > 1.5


def test_box_on_wall_is_reconstructed_within_a_voxel():
    volume = fuse(with_box=True)
    xyz, _, _ = volume.surface(min_weight=2)
    error = distance_to_scene(xyz.astype(np.float64), with_box=True)
    assert np.median(error) < 0.004
    assert np.percentile(error, 99) < 0.02
    front = (np.abs(xyz[:, 2] - BOX[0][2]) < 0.01) & (np.abs(xyz[:, 0]) < 0.25) & (np.abs(xyz[:, 1]) < 0.15)
    assert front.sum() > 300                                     # the box's front face is there


def test_wrong_poses_give_a_worse_reconstruction():
    """The fusion uses the poses it is given: shifting them along z moves the surface."""
    volume = fusion.TSDFVolume(0.02)
    for T_wc in camera_poses():
        shifted = T_wc.copy()
        shifted[2, 3] += 0.10
        volume.integrate(render_depth(T_wc, False), K, shifted)
    xyz, _, _ = volume.surface(min_weight=2)
    assert abs(np.median(xyz[:, 2]) - (WALL_Z + 0.10)) < 0.005


def test_volume_grows_incrementally_and_ignores_empty_frames():
    volume = fusion.TSDFVolume(0.02)
    sizes = []
    for T_wc in camera_poses():
        volume.integrate(render_depth(T_wc, True), K, T_wc)
        sizes.append(len(volume))
    assert all(b >= a for a, b in zip(sizes, sizes[1:])) and sizes[-1] > sizes[0]
    assert np.all(np.diff(volume.keys) > 0)                      # keys stay sorted and unique
    volume.integrate(np.zeros(HW, np.float32), K, np.eye(4))
    assert len(volume) == sizes[-1] and volume.n_integrated == len(sizes) + 1
    empty = fusion.TSDFVolume(0.02).surface()
    assert empty[0].shape == (0, 3) and empty[1].shape == (0, 3)


def test_clean_depth_masks_range_confidence_and_edges():
    depth = np.full((20, 20), 1.0, np.float32)
    depth[:, 10:] = 2.0                 # a depth step down the middle
    depth[0, 0] = 6.0                   # too far
    depth[1, 0] = np.nan
    conf = np.full((20, 20), 2, np.uint8)
    conf[19, 0] = 1
    out = fusion.clean_depth(depth, conf, min_conf=2, max_depth=4.5, edge_tol=0.05, edge_px=2)
    assert out[0, 0] == 0 and out[1, 0] == 0 and out[19, 0] == 0
    assert np.all(out[5:15, 8:12] == 0)                         # two pixels either side of the step
    assert np.all(out[5:15, :7] == 1.0) and np.all(out[5:15, 13:] == 2.0)
    no_edges = fusion.clean_depth(depth, conf, edge_tol=None)
    assert np.all(no_edges[5:15, 8:12] > 0)
    assert depth[0, 0] == 6.0                                    # the input is not modified


def test_voxel_size_follows_scene_scale():
    room = fusion.auto_voxel_size(np.full(100, 1.2), 180.0)
    table = fusion.auto_voxel_size(np.full(100, 0.48), 180.0)
    assert room == pytest.approx(0.010) and table == pytest.approx(0.004)
    assert fusion.auto_voxel_size(np.full(10, 0.05), 180.0) == fusion.VOXEL_LIMITS[0]
    assert fusion.auto_voxel_size(np.full(10, 50.0), 180.0) == fusion.VOXEL_LIMITS[1]
    with pytest.raises(ValueError):
        fusion.auto_voxel_size(np.zeros(5), 180.0)


# ------------------------------------------------------------------ views
def test_look_at_projects_target_to_centre_and_up_to_the_top():
    up = np.array([0.0, -1.0, 0.0])                              # OpenCV-style world: +y is down
    target = np.array([0.5, 0.2, 3.0])
    cam = viz.look_at([0.0, -1.0, 0.0], target, up, 640, 480)
    uv, z = cam.project(np.stack([target, target + 0.3 * up]))
    assert np.allclose(uv[0], [319.5, 239.5], atol=1e-6) and z[0] > 0
    assert uv[1, 1] < uv[0, 1] - 10 and abs(uv[1, 0] - uv[0, 0]) < 1e-6   # "up" is drawn above


def test_view_path_keeps_scene_and_trajectory_in_frame_at_any_scale():
    rng = np.random.default_rng(0)
    for scale in (0.2, 1.0, 5.0):                                # table top, room, hall
        T_wc = smooth_trajectory(40, length=scale)
        points = scale * (rng.uniform(-1, 1, (4000, 3)) * [1.5, 0.5, 1.0] + [0.5, 0.3, 2.0])
        up = viz.scene_up(T_wc)
        view = viz.ViewPath(points, T_wc[:, :3, 3], up, viz.scene_heading(T_wc, up),
                            max_azimuth_deg=50, width=640, height=360)
        assert view.distance == pytest.approx(view.distance / scale * scale) and view.distance > scale
        for azimuth in (-50.0, 0.0, 50.0):
            cam = view.camera(azimuth)
            uv, z = cam.project(T_wc[:, :3, 3])
            assert np.all(z > cam.near)
            assert np.all((uv[:, 0] >= 0) & (uv[:, 0] <= 639) & (uv[:, 1] >= 0) & (uv[:, 1] <= 359))
            uv_scene, _ = cam.project(points)
            inside = (uv_scene[:, 0] >= 0) & (uv_scene[:, 0] <= 639) & (uv_scene[:, 1] >= 0) & (uv_scene[:, 1] <= 359)
            assert inside.mean() > 0.9


def test_view_path_uses_the_safe_area_that_shows_the_scene_larger():
    T_wc = smooth_trajectory(40)
    points = np.random.default_rng(0).uniform(-1, 1, (4000, 3)) * [3.0, 0.3, 0.5] + [0.5, 0.3, 2.0]   # wide, flat
    up = viz.scene_up(T_wc)
    areas = ((0.0, 0.5, 1.0, 0.8), (0.0, 0.1, 0.4, 0.8))          # a wide band and a narrow block
    view = viz.ViewPath(points, T_wc[:, :3, 3], up, viz.scene_heading(T_wc, up), max_azimuth_deg=10,
                        width=640, height=360, safe_areas=areas)
    assert view.safe_area == areas[0]
    uv, _ = view.camera(0.0).project(T_wc[:, :3, 3])
    assert np.all((uv[:, 1] >= 0.5 * 360 - 1) & (uv[:, 1] <= 0.8 * 360 + 1))
    uv_mid, _ = view.camera(0.0, centred=True).project(view.centre[None])
    assert np.allclose(uv_mid[0], [319.5, 179.5])


def test_scene_up_prefers_gravity_and_falls_back_to_the_cameras():
    T_wc = smooth_trajectory(20)
    assert np.allclose(viz.scene_up(T_wc), [0, -1, 0], atol=1e-9)
    assert np.allclose(viz.scene_up(T_wc, np.array([0.0, 0.0, 2.0])), [0, 0, 1])
    heading = viz.scene_heading(T_wc, viz.scene_up(T_wc))
    assert abs(heading @ viz.scene_up(T_wc)) < 1e-9 and heading[2] > 0.9


# ------------------------------------------------------------------ renderer
def test_renderer_draws_points_and_trajectory_where_they_project():
    up = np.array([0.0, -1.0, 0.0])
    cam = viz.look_at([0.0, -2.0, -3.0], [0.0, 0.0, 2.0], up, 320, 240)
    renderer = viz.Renderer(320, 240)
    renderer.begin(cam)
    background = renderer.image.copy()
    assert background.shape == (240, 320, 3) and background.dtype == np.uint8

    grid = np.stack(np.meshgrid(np.linspace(-1, 1, 60), np.linspace(1, 3, 60)), axis=-1).reshape(-1, 2)
    floor = np.stack([grid[:, 0], np.zeros(len(grid)), grid[:, 1]], axis=1)
    normals = np.tile(up, (len(floor), 1))
    colours = viz.lambert(np.full((len(floor), 3), 200, np.uint8), normals, up)
    assert np.all(colours == 200)                                 # lit head-on: full brightness
    renderer.points(floor, colours, size_m=0.05)
    assert renderer.image.shape == (240, 320, 3) and renderer.image.dtype == np.uint8
    drawn = np.isfinite(renderer.zbuffer)
    uv, z = cam.project(floor)
    hit = drawn[np.rint(uv[:, 1]).astype(int), np.rint(uv[:, 0]).astype(int)]
    assert hit.all() and drawn.mean() < 0.9                       # every point landed; not the whole frame

    trajectory = np.stack([np.linspace(-0.8, 0.8, 30), np.full(30, -0.3), np.linspace(1.2, 2.8, 30)], axis=1)
    orange = np.array(viz.COLORS["estimate"])
    renderer.polyline(trajectory, orange, thickness=3)
    uv, _ = cam.project(trajectory)
    for u, v in np.rint(uv).astype(int):
        assert np.abs(renderer.image[v, u].astype(int) - orange).max() < 40
    is_orange = np.abs(renderer.image.astype(int) - orange).max(axis=2) < 40
    rows, cols = np.nonzero(is_orange)
    assert cols.min() >= uv[:, 0].min() - 4 and cols.max() <= uv[:, 0].max() + 4   # nothing drawn elsewhere

    renderer.frustum(np.eye(4), K, HW, 0.3, orange)
    renderer.title("title", "subtitle")
    renderer.legend([("estimate", orange, "line"), ("points", (0, 255, 0), "dot")], "status")
    renderer.inset(np.full((60, 80, 3), 255, np.uint8), label="rgb")
    assert np.all(renderer.image[20:45, 240:300] == 255)          # the inset sits top-right
    assert renderer.image.shape == (240, 320, 3)


def test_3d_tracks_are_hidden_behind_the_surface():
    up = np.array([0.0, -1.0, 0.0])
    cam = viz.look_at([0.0, 0.0, 0.0], [0.0, 0.0, 2.0], up, 320, 240)
    renderer = viz.Renderer(320, 240)
    renderer.begin(cam)
    grid = np.stack(np.meshgrid(np.linspace(-0.5, 0.5, 80), np.linspace(-0.5, 0.5, 80)), axis=-1).reshape(-1, 2)
    wall = np.column_stack([grid, np.full(len(grid), 2.0)])
    renderer.points(wall, np.full((len(wall), 3), 120, np.uint8), size_m=0.03)
    tails = np.full((3, 4, 3), np.nan)
    tails[:, 0] = [[-0.2, 0.0, 1.5], [-0.1, 0.0, 1.5], [0.0, 0.0, 1.5]]     # in front of the wall
    tails[:, 1] = [0.2, 0.1, 3.0]                                            # behind it
    tails[:, 2] = [0.9, 0.0, 3.0]                                            # beside it: nothing in front
    colours = np.tile(np.array(viz.COLORS["inlier"], np.uint8), (4, 1))
    visible = renderer.tracks(tails, colours)
    assert visible.tolist() == [True, False, True, False]                    # point 3 has no position
    (u, v), _ = cam.project(tails[-1, 0])[0][0], None
    assert np.abs(renderer.image[int(round(v)), int(round(u))].astype(int) - viz.COLORS["inlier"]).max() < 30


def test_2d_tracks_title_card_and_world_lifting():
    picture = np.zeros((90, 120, 3), np.uint8)
    tails = np.full((4, 2, 2), np.nan)
    tails[:, 0] = [[40, 40], [60, 60], [80, 80], [100, 100]]                 # original pixels, picture is half size
    out = viz.draw_tracks_2d(picture, tails, np.array([[0, 255, 0], [255, 0, 0]], np.uint8), scale=0.5)
    assert out.shape == picture.shape and picture.max() == 0
    assert out[50, 50, 1] > 200 and out[35, 35, 1] > 100 and out[:, :, 0].max() == 0   # dot, tail, no red track

    card = viz.title_card([("Title", 1.0, viz.COLORS["text"]), ("", 0, viz.COLORS["text"]),
                           ("detail", 0.5, viz.COLORS["muted"])], 640, 360)
    assert card.shape == (360, 640, 3) and (card > 200).any()

    T_wc = smooth_trajectory(5)
    X_world = np.random.default_rng(1).uniform(-1, 1, (7, 3)) + [0, 0, 3]
    X_cam = np.stack([world_to_camera(T, X_world) for T in T_wc])
    X_cam[2, 3] = np.nan
    lifted = viz.to_world(X_cam, T_wc)
    assert np.isnan(lifted[2, 3]).all()
    assert np.nanmax(np.abs(lifted - X_world[None])) < 1e-12

    A, B = viz.frustum_segments(np.eye(4), K, HW, 0.5)
    assert A.shape == B.shape == (10, 3) and np.allclose(A[0], 0) and np.isclose(B[:4, 2], 0.5).all()


def test_solver_point_labels_match_the_chain():
    rng = np.random.default_rng(3)
    T_wc = smooth_trajectory(12)
    X_world = rng.uniform(-1, 1, (80, 3)) * [2, 1, 1] + [0, 0, 4]
    X = np.stack([world_to_camera(T, X_world) for T in T_wc])
    X[:, :10] += rng.uniform(0.3, 0.6, (12, 10, 3))               # ten points move on their own
    valid = np.ones(X.shape[:2], bool)
    valid[:, 70:] = False                                         # ten points fail the filters
    chaining = dict(mode="keyframe", kf_step=5, step=1)
    solver = dict(method="ransac_kabsch", refit=True, thresh=0.03, iters=64, min_inliers=6, seed=0)
    labels = viz.solver_point_labels(X, valid, chaining, solver)
    _, info = chain(X, valid, solver=solver, **chaining)
    assert labels.shape == valid.shape
    assert [(row == viz.INLIER).sum() for row in labels[1:]] == [p["inlier_count"] for p in info["pairs"]]
    assert np.all(labels[1:, :10] == viz.REJECTED)
    assert np.all(labels[1:, 10:70] == viz.INLIER)
    assert np.all(labels[:, 70:] == viz.UNUSED)
    assert np.array_equal(labels[0], labels[1])
