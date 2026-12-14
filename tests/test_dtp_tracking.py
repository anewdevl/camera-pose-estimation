"""Query-point selection (the part of tracking that needs no model)."""
import numpy as np

from dtp.geometry import scale_K
from dtp.tracking import depth_valid_mask, model_size, select_points


def test_depth_mask_drops_invalid_far_low_confidence_and_edges():
    depth = np.full((30, 40), 2.0, np.float32)
    depth[:, 25:] = 3.0           # a step
    depth[5:8, 5:8] = 0.0         # a hole
    depth[20:, :10] = 6.0         # too far
    conf = np.full((30, 40), 2, np.uint8)
    conf[12:15, 12:15] = 1
    mask = depth_valid_mask(depth, conf, edge_px=2, max_depth=4.5)
    assert mask[15, 18] and mask[10, 34]
    assert not mask[6, 6] and not mask[25, 5] and not mask[13, 13]
    assert not mask[10, 24] and not mask[10, 27] and not mask[6, 9]     # near the step / the hole
    assert mask[10, 21] and mask[10, 29]


def test_select_points_spread_textured_and_on_valid_depth():
    rng = np.random.default_rng(0)
    rgb = (rng.random((240, 320, 3)) * 255).astype(np.uint8)
    depth = np.full((60, 80), 2.0, np.float32)
    depth[:, 40:] = 0.0           # no depth on the right half
    K_depth = np.array([[60.0, 0, 39.5], [0, 60.0, 29.5], [0, 0, 1]])
    K_rgb = scale_K(K_depth, 4)
    uv = select_points(rgb, depth, None, K_rgb, K_depth, n=100)
    assert uv.dtype == np.float32 and 60 <= len(uv) <= 100
    assert uv[:, 0].max() < 160 - 4 * 3 and uv.min() >= 8          # left half, off the border
    gaps = np.linalg.norm(uv[:, None] - uv[None], axis=-1) + 1e9 * np.eye(len(uv))
    assert gaps.min() >= 16                                           # nms radius
    assert len(np.unique((uv // [40, 40]).astype(int), axis=0)) >= 18  # of 24 cells on the left half
    assert len(select_points(rgb, np.zeros((60, 80), np.float32), None, K_rgb, K_depth)) == 0
    assert len(select_points(rgb, n=50)) == 50                        # no depth: whole image


def test_model_size_is_a_multiple_of_16():
    assert model_size(1440, 1920, 512) == (384, 512)
    assert model_size(480, 640, None) == (480, 640)
