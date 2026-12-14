"""Stray Scanner loading on a tiny synthetic capture, including the dropped first video frame."""
import json

import cv2
import numpy as np
import pytest

from dtp import io
from dtp.tracks import Tracks, load_tracks, save_tracks

H, W, h, w = 48, 64, 12, 16


def _write_capture(root, n_rows: int, n_video: int, first_video_row: int):
    """Row r has depth r+1 mm... and video frames whose brightness encodes the row they show."""
    (root / "depth").mkdir(parents=True)
    (root / "confidence").mkdir()
    lines = ["timestamp, frame, x, y, z, qx, qy, qz, qw, fx, fy, cx, cy"]
    for r in range(n_rows):
        cv2.imwrite(str(root / "depth" / f"{r:06d}.png"), np.full((h, w), 1000 + r, np.uint16))
        cv2.imwrite(str(root / "confidence" / f"{r:06d}.png"), np.full((h, w), r % 3, np.uint8))
        lines.append(f"{10 + r / 30:.6f}, {r:06d}, {0.1 * r}, 0, 0, 0, 0, 0, 1, {50 + r}, {50 + r}, 31.5, 23.5")
    (root / "odometry.csv").write_text("\n".join(lines) + "\n")
    writer = cv2.VideoWriter(str(root / "rgb.mp4"), cv2.VideoWriter_fourcc(*"mp4v"), 30, (W, H))
    for k in range(n_video):
        writer.write(np.full((H, W, 3), 20 * (first_video_row + k), np.uint8))
    writer.release()


def _row_shown(frame: np.ndarray) -> int:
    return int(round(frame.mean() / 20))


def test_video_one_frame_short_pairs_frame_k_with_row_k_plus_1(tmp_path):
    _write_capture(tmp_path / "cap", n_rows=10, n_video=9, first_video_row=1)
    cap = io.load_stray(tmp_path / "cap")
    assert cap.video_offset == 1 and len(cap) == 9
    assert cap.frame_idx.tolist() == list(range(9))
    assert np.allclose(cap.depth[:, 0, 0], 1.001 + 0.001 * np.arange(9))   # rows 1..9
    assert np.allclose(cap.T_wc_arkit[:, 0, 3], 0.1 * np.arange(1, 10))
    assert np.allclose(cap.K_rgb[:, 0, 0], 51 + np.arange(9))
    assert cap.conf[:, 0, 0].tolist() == [(r % 3) for r in range(1, 10)]
    assert [_row_shown(cap.rgb[i]) for i in (0, 4, 8)] == [1, 5, 9]
    assert cap.rgb.shape == (9, H, W, 3) and cap.rgb_hw == (H, W) and cap.depth_hw == (h, w)


def test_selecting_frames_reads_only_those_rows(tmp_path):
    _write_capture(tmp_path / "cap", n_rows=10, n_video=9, first_video_row=1)
    cap = io.load_stray(tmp_path / "cap", frames=np.array([3, 4, 7]))
    assert cap.frame_idx.tolist() == [3, 4, 7]
    assert np.allclose(cap.depth[:, 0, 0], [1.004, 1.005, 1.008])
    assert [_row_shown(f) for f in cap.rgb[:]] == [4, 5, 8]
    assert [_row_shown(f) for f in cap.rgb[np.array([2, 0])]] == [8, 4]
    assert np.allclose(np.diff(cap.timestamps), [1 / 30, 3 / 30], atol=1e-5)
    with pytest.raises(IndexError):
        io.load_stray(tmp_path / "cap", frames=np.array([9]))


def test_equal_counts_use_no_offset(tmp_path):
    _write_capture(tmp_path / "cap", n_rows=6, n_video=6, first_video_row=0)
    cap = io.load_stray(tmp_path / "cap")
    assert cap.video_offset == 0 and len(cap) == 6
    assert np.allclose(cap.depth[:, 0, 0], 1.0 + 0.001 * np.arange(6))
    assert _row_shown(cap.rgb[2]) == 2


def test_intrinsics_are_scaled_to_the_depth_resolution(tmp_path):
    _write_capture(tmp_path / "cap", n_rows=4, n_video=4, first_video_row=0)
    cap = io.load_stray(tmp_path / "cap")
    assert np.allclose(cap.K_depth[0], [[12.5, 0, 7.5], [0, 12.5, 5.5], [0, 0, 1]])


def test_capture_config_and_segments(tmp_path):
    cfg = io.load_capture_config("cap01_14pro")
    assert cfg["name"] == "cap01_14pro" and cfg["path"].replace("\\", "/").endswith("data/cap01_14pro")
    assert io.segment_names(cfg) == ["easy", "medium", "hard"]
    frames = io.segment_frames(cfg, "easy")
    assert frames[0] == 2250 and frames[-1] == 2699 and len(frames) == 450
    with pytest.raises(KeyError):
        io.segment_frames(cfg, "nope")
    with pytest.raises(FileNotFoundError):
        io.load_capture_config("no_such_capture")
    other = tmp_path / "mine.json"
    other.write_text(json.dumps({"capture": str(tmp_path), "segments": {"a": {"start": 0, "end": 3}}}))
    assert io.load_capture_config(other)["name"] == "mine"
    assert io.cache_dir("mine", "a") == io.REPO_ROOT / "cache" / "mine" / "a"
    assert io.results_dir("mine") == io.REPO_ROOT / "results" / "mine"


def test_tracks_roundtrip(tmp_path):
    rng = np.random.default_rng(0)
    tracks = Tracks(rng.uniform(0, 50, (4, 7, 2)), rng.random((4, 7)) > 0.5, rng.random((4, 7)),
                    np.array([0, 0, 0, 1, 1, 2, 3]), np.arange(100, 104), {"tracker": "toy"})
    save_tracks(tmp_path / "t" / "tracks.npz", tracks)
    back = load_tracks(tmp_path / "t" / "tracks.npz")
    for key in ("uv", "vis", "conf", "query_frame", "frame_idx"):
        assert np.array_equal(getattr(back, key), getattr(tracks, key))
    assert back.meta == {"tracker": "toy"} and back.uv.dtype == np.float32
    assert back.subset([1, 3]).n_points == 2 and back.n_frames == 4
    with pytest.raises(ValueError):
        Tracks(np.zeros((4, 7, 2)), np.zeros((4, 6), bool), np.zeros((4, 7)), np.zeros(7))


def test_model_depth_and_references(tmp_path):
    folder = tmp_path / "depth_model"
    folder.mkdir()
    np.save(folder / "depth.npy", np.arange(5, dtype=np.float16)[:, None, None] * np.ones((5, 3, 4), np.float16))
    np.save(folder / "K.npy", np.repeat(np.eye(3)[None], 5, 0) * np.arange(1, 6)[:, None, None])
    np.save(folder / "frame_idx.npy", np.arange(200, 205))
    depth, K = io.load_model_depth(folder, np.array([201, 202, 203]))
    assert depth[:, 0, 0].tolist() == [1, 2, 3] and K[:, 0, 0].tolist() == [2, 3, 4]
    depth, _ = io.load_model_depth(folder, np.array([204, 200]))
    assert depth[:, 0, 0].tolist() == [4, 0]
    with pytest.raises(KeyError):
        io.load_model_depth(folder, np.array([199]))
    np.savez(tmp_path / "traj_pgt_vggt.npz", T_wc=np.repeat(np.eye(4)[None], 3, 0),
             frame_idx=np.array([0, 10, 20]), metric=False)
    ref = io.load_reference(tmp_path / "traj_pgt_vggt.npz")
    assert (ref.name, ref.kind, ref.metric) == ("vggt", "pseudo_gt", False)
