"""Geometry and point filters on a hand-made depth map."""
import numpy as np
import pytest

from dtp import filters
from dtp.geometry import (backproject_depth, lift_tracks, map_uv, project, sample_depth, scale_K,
                          unproject)
from dtp.tracks import Tracks

H, W, SCALE = 20, 30, 4                       # depth 20x30, "RGB" 80x120
K_DEPTH = np.array([[25.0, 0, 14.5], [0, 25.0, 9.5], [0, 0, 1]])
K_RGB = scale_K(K_DEPTH, SCALE)


def _toy():
    """Depth 2 m; a 3 m step from column 20 on; a hole; a far patch; a low-confidence patch."""
    depth = np.full((H, W), 2.0, np.float32)
    depth[:, 20:] = 3.0
    depth[2:4, 2:4] = 0.0                     # hole
    depth[15:, :6] = 6.0                      # too far
    conf = np.full((H, W), 2, np.uint8)
    conf[8:12, 8:12] = 1
    points_depth = np.array([
        [12.3, 5.4],    # 0 clean
        [19.5, 5.0],    # 1 between the 2 m and 3 m columns
        [18.0, 5.0],    # 2 two pixels from the step
        [2.5, 2.5],     # 3 in the hole
        [3.0, 17.0],    # 4 too far
        [9.6, 9.6],     # 5 low LiDAR confidence
        [40.0, 5.0],    # 6 outside the image
        [14.0, 14.0],   # 7 clean, tracker says invisible
        [15.0, 3.0],    # 8 clean, tracker confidence low
    ])
    uv = map_uv(points_depth, K_DEPTH, K_RGB).astype(np.float32)
    vis = np.ones(len(uv), bool)
    vis[7] = False
    track_conf = np.ones(len(uv), np.float32)
    track_conf[8] = 0.3
    tracks = Tracks(uv[None], vis[None], track_conf[None], np.zeros(len(uv), int))
    lifted = lift_tracks(tracks, depth[None], K_DEPTH[None], K_RGB[None], conf[None])
    return tracks, lifted, depth, conf


def test_scale_K_and_map_uv_keep_pixel_centres():
    corner = map_uv(np.array([[-0.5, -0.5]]), K_DEPTH, K_RGB)   # the image corner stays the corner
    assert np.allclose(corner, [[-0.5, -0.5]])
    assert np.allclose(map_uv(np.array([[0.0, 0.0]]), K_DEPTH, K_RGB), [[1.5, 1.5]])
    assert np.allclose(scale_K(np.stack([K_RGB, K_RGB]), 1 / SCALE), np.stack([K_DEPTH, K_DEPTH]))


def test_unproject_project_roundtrip():
    uv = np.array([[3.0, 4.0], [20.0, 11.5]])
    X = unproject(uv, np.array([2.0, 5.0]), K_DEPTH)
    assert np.allclose(X[:, 2], [2.0, 5.0])
    uv_back, z = project(X, K_DEPTH)
    assert np.allclose(uv_back, uv) and np.allclose(z, [2.0, 5.0])
    cloud = backproject_depth(np.full((H, W), 2.0), K_DEPTH)
    assert cloud.shape == (H * W, 3) and np.allclose(project(cloud, K_DEPTH)[0][W + 2], [2, 1])


def test_sample_depth_rules():
    _, _, depth, _ = _toy()
    uv = np.array([[12.3, 5.4], [19.4, 5.0], [2.5, 2.5], [1.6, 1.6], [40.0, 5.0]])
    assert np.allclose(sample_depth(depth, uv), [2.0, 2.4, 0.0, 0.0, 0.0])        # bilinear
    assert np.allclose(sample_depth(depth, uv, "nearest"), [2.0, 2.0, 0.0, 0.0, 0.0])
    with pytest.raises(ValueError):
        sample_depth(depth, uv, "cubic")


def test_lift_gives_the_point_behind_the_pixel():
    tracks, lifted, _, _ = _toy()
    assert lifted.tracked[0].tolist() == [True] * 6 + [False, True, True]
    assert lifted.has_depth[0].tolist() == [True, True, True, False, True, True, False, True, True]
    assert np.isnan(lifted.X[0, 3]).all() and np.isnan(lifted.X[0, 6]).all()
    uv, z = project(lifted.X[0, [0, 4]], K_RGB)
    assert np.allclose(uv, tracks.uv[0, [0, 4]], atol=1e-4) and np.allclose(z, [2.0, 6.0])
    assert lifted.depth_conf[0, 5] == 1 and lifted.depth_conf[0, 0] == 2


def test_each_filter_removes_exactly_its_own_points():
    tracks, lifted, _, _ = _toy()
    removed = lambda mask: np.flatnonzero(filters.all_tracked(lifted)[0] & ~mask[0]).tolist()
    assert np.flatnonzero(~filters.all_tracked(lifted)[0]).tolist() == [3, 6]
    assert removed(filters.visibility(tracks)) == [7]
    assert removed(filters.track_confidence(tracks)) == [8]
    assert removed(filters.depth_range(lifted)) == [4]
    assert removed(filters.depth_range(lifted, z_min=2.2, z_max=None)) == [0, 2, 5, 7, 8]
    assert removed(filters.lidar_confidence(lifted)) == [5]
    assert removed(filters.lidar_confidence(lifted, min_conf=1)) == []
    assert removed(filters.edge_guard(lifted)) == [1]              # straddles the step
    assert removed(filters.edge_guard(lifted, edge_tol=0.6)) == []
    assert removed(filters.edge_band(lifted)) == [1, 2]            # within 2 px of the step


def test_combine_default_all_points_and_subsets():
    tracks, lifted, _, _ = _toy()
    kept = lambda spec: np.flatnonzero(filters.combine(tracks, lifted, spec)[0]).tolist()
    assert kept(None) == [0, 2, 8]                                  # the default setting
    assert kept(filters.NO_FILTERS) == [0, 1, 2, 4, 5, 7, 8]        # "all tracked points"
    assert kept({"edge_band_m": 0.10}) == [0, 8]
    assert kept({"track_conf_min": 0.6}) == [0, 2]
    assert kept({**filters.NO_FILTERS, "lidar_conf_min": 2}) == [0, 1, 2, 4, 7, 8]
    with pytest.raises(KeyError):
        filters.combine(tracks, lifted, {"visiblity": True})
    stats = filters.kept_fractions(tracks, lifted)
    assert stats["n_all_tracked"] == 7 and np.isclose(stats["combined"], 3 / 7)
    assert np.isclose(stats["visibility"], 6 / 7) and "track_confidence" not in stats


def test_points_before_their_query_frame_are_not_tracked():
    tracks, _, depth, conf = _toy()
    two = Tracks(np.repeat(tracks.uv, 2, 0), np.ones((2, 9), bool), np.ones((2, 9)),
                 np.array([0, 1, 0, 0, 0, 0, 0, 0, 0]))
    lifted = lift_tracks(two, np.stack([depth, depth]), np.stack([K_DEPTH] * 2), np.stack([K_RGB] * 2))
    assert not lifted.tracked[0, 1] and lifted.tracked[1, 1]
    assert not lifted.has_conf_map and filters.lidar_confidence(lifted).all()


def test_confidence_map_at_another_resolution_than_the_depth():
    tracks, lifted, depth, conf = _toy()
    fine = np.kron(depth, np.ones((2, 2), np.float32))               # "model" depth, 40x60
    K_fine = scale_K(K_DEPTH, 2)
    lifted_fine = lift_tracks(tracks, fine[None], K_fine[None], K_RGB[None], conf[None], K_DEPTH[None])
    assert np.array_equal(lifted_fine.depth_conf, lifted.depth_conf)
    assert np.allclose(lifted_fine.z[0, [0, 4]], [2.0, 6.0])
