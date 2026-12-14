#!/usr/bin/env python
"""Run PromptDA and / or Video Depth Anything on every segment of a capture.

    python scripts/infer_depth.py <capture> [--models promptda vda] [--segments S ...]

Writes ``cache/<capture>/<segment>/depth_promptda/`` and ``depth_vda/`` (``depth.npy``
float16 metres, ``K.npy``, ``frame_idx.npy``, ``notes.json``), the folders the pipeline
reads with ``{"depth": {"source": "depth_promptda"}}`` and ``scripts/exp_depth.py``
compares. An existing folder is kept unless ``--overwrite`` is given.

Settings (fixed before any pose result was looked at):

* **PromptDA** (``depth-anything/prompt-depth-anything-vitl``): the RGB frame resized so
  its long side is 1008 px (a multiple of 14), prompted with that frame's raw LiDAR depth
  map. Frames and LiDAR are paired by ``dtp.io.load_stray``, which handles the dropped
  first video frame of iPhone exports (the official ``infer_stray_scan.py`` does not).
* **Video Depth Anything**, metric model (encoder ``vitb`` by default; ``vitl`` peaked
  at 6 791 MiB device-wide in this mode on an A100), run in streaming mode on the segment's frames as one clip, input size 518.
  It sees RGB only: no LiDAR.
* Both are stored at half the PromptDA working resolution (1008x756 -> 504x378) with the
  intrinsics scaled to match.

Needs torch and the official model code, which is not a pip package: ``PromptDA`` and
``Video-Depth-Anything`` cloned into ``<repo>/third_party/`` (or ``$DTP_THIRD_PARTY``).
Checkpoints come from the official Hugging Face repositories on first use. Runs on CUDA,
Apple MPS or CPU; expect roughly 0.5 s (PromptDA) and 0.4 s (VDA) per frame on an
Apple-silicon laptop. Frames used: those of ``tracks.npz`` when the segment has tracks,
otherwise the whole segment.
"""
from __future__ import annotations

import argparse
import contextlib
import os
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import cv2  # noqa: E402
import numpy as np  # noqa: E402

from dtp import depth_sources, io  # noqa: E402
from dtp.geometry import scale_K  # noqa: E402

PROMPTDA_REPO = "depth-anything/prompt-depth-anything-vitl"
PROMPTDA_LONG_SIDE = 1008
VDA_INPUT_SIZE = 518
VDA_ENCODERS = {   # model sizes as in the official run.py
    "vits": dict(encoder="vits", features=64, out_channels=[48, 96, 192, 384]),
    "vitb": dict(encoder="vitb", features=128, out_channels=[96, 192, 384, 768]),
    "vitl": dict(encoder="vitl", features=256, out_channels=[256, 512, 1024, 1024]),
}
VDA_REPO_SUFFIX = {"vits": "Small", "vitb": "Base", "vitl": "Large"}


def third_party(name: str) -> Path:
    folder = Path(os.environ.get("DTP_THIRD_PARTY", io.REPO_ROOT / "third_party")) / name
    if not folder.is_dir():
        raise SystemExit(f"official model code not found at {folder}; clone it there or set DTP_THIRD_PARTY")
    if str(folder) not in sys.path:
        sys.path.insert(0, str(folder))
    return folder


def working_hw(rgb_hw: tuple[int, int], long_side: int = PROMPTDA_LONG_SIDE) -> tuple[int, int]:
    """PromptDA input size: long side at most ``long_side``, both sides multiples of 14."""
    H, W = rgb_hw
    if max(H, W) <= long_side:
        return H // 14 * 14, W // 14 * 14
    s = (long_side // 14 * 14) / max(H, W)
    return int(H * s // 14 * 14), int(W * s // 14 * 14)


def pick_device(name: str) -> str:
    import torch
    if name != "auto":
        return name
    if torch.cuda.is_available():
        return "cuda"
    return "mps" if torch.backends.mps.is_available() else "cpu"


def half_precision(device: str):
    import torch
    if device in ("cuda", "mps"):
        return torch.autocast(device_type=device, dtype=torch.float16)
    return contextlib.nullcontext()


def release(device: str) -> None:
    import gc

    import torch
    gc.collect()
    if device == "mps":
        torch.mps.empty_cache()
    elif device == "cuda":
        torch.cuda.empty_cache()


def resized(frame: np.ndarray, hw: tuple[int, int]) -> np.ndarray:
    return frame if frame.shape[:2] == tuple(hw) else cv2.resize(frame, (hw[1], hw[0]),
                                                                 interpolation=cv2.INTER_AREA)


def run_promptda(cap: io.Capture, device: str, work_hw: tuple[int, int], store_hw: tuple[int, int]
                 ) -> tuple[np.ndarray, dict]:
    """PromptDA on every frame of ``cap``; returns depth (N,*store_hw) and notes."""
    import torch
    third_party("PromptDA")
    from promptda.promptda import PromptDA
    model = PromptDA.from_pretrained(PROMPTDA_REPO).to(device).eval()
    out = np.zeros((len(cap),) + tuple(store_hw), np.float32)
    start = time.time()
    for k in range(len(cap)):
        image = torch.from_numpy(resized(cap.rgb[k], work_hw).astype(np.float32) / 255.0)
        image = image.permute(2, 0, 1)[None].to(device)
        prompt = torch.from_numpy(np.ascontiguousarray(cap.depth[k], np.float32))[None, None].to(device)
        with torch.no_grad(), half_precision(device):
            pred = model.predict(image, prompt)[0, 0].float().cpu().numpy()
        out[k] = depth_sources.resize_depth(pred[None], np.eye(3)[None], store_hw)[0][0]
        if k % 50 == 0:
            print(f"    promptda {k}/{len(cap)}  {(time.time() - start) / (k + 1):.2f} s/frame", flush=True)
    runtime = time.time() - start
    del model
    release(device)
    return out, dict(model=PROMPTDA_REPO, working_resolution_hw=list(work_hw), device=device,
                     half_precision=device != "cpu", runtime_s=runtime, s_per_frame=runtime / len(cap),
                     prompt="raw LiDAR depth of the same frame (no confidence filtering)")


def run_vda(cap: io.Capture, device: str, store_hw: tuple[int, int], encoder: str
            ) -> tuple[np.ndarray, dict]:
    """Metric Video Depth Anything, streaming mode, on the frames of ``cap`` as one clip."""
    import torch
    from huggingface_hub import hf_hub_download
    third_party("Video-Depth-Anything")
    from video_depth_anything.video_depth_stream import VideoDepthAnything
    checkpoint = hf_hub_download(f"depth-anything/Metric-Video-Depth-Anything-{VDA_REPO_SUFFIX[encoder]}",
                                 f"metric_video_depth_anything_{encoder}.pth")
    model = VideoDepthAnything(**VDA_ENCODERS[encoder])
    model.load_state_dict(torch.load(checkpoint, map_location="cpu"), strict=True)
    model = model.to(device).eval()
    out = np.zeros((len(cap),) + tuple(store_hw), np.float32)
    start = time.time()
    for k in range(len(cap)):
        out[k] = model.infer_video_depth_one(resized(cap.rgb[k], store_hw), input_size=VDA_INPUT_SIZE,
                                             device=device, fp32=device == "cpu")
        if k % 100 == 0:
            print(f"    vda {k}/{len(cap)}  {(time.time() - start) / (k + 1):.2f} s/frame", flush=True)
    runtime = time.time() - start
    del model
    release(device)
    return out, dict(model=f"Metric-Video-Depth-Anything-{VDA_REPO_SUFFIX[encoder]} ({encoder})",
                     checkpoint=Path(checkpoint).name, inference="stream", input_size=VDA_INPUT_SIZE,
                     device=device, half_precision=device != "cpu", runtime_s=runtime,
                     s_per_frame=runtime / len(cap),
                     video="the segment's frames only, in order, as one clip (no LiDAR input)")


def segment_frames(capture_cfg: dict, segment: str) -> np.ndarray:
    """Frames to process: those of the segment's tracks if it has any, else the whole segment."""
    tracks = io.cache_dir(capture_cfg["name"], segment) / "tracks.npz"
    if tracks.is_file():
        with np.load(tracks, allow_pickle=False) as z:
            return np.asarray(z["frame_idx"], np.int64)
    return io.segment_frames(capture_cfg, segment)


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("capture", help="capture name (configs/<capture>.json)")
    parser.add_argument("--models", nargs="+", default=["promptda", "vda"], choices=["promptda", "vda"])
    parser.add_argument("--segments", nargs="+", default=None, help="default: every segment")
    parser.add_argument("--vda-encoder", choices=sorted(VDA_ENCODERS), default="vitb")
    parser.add_argument("--device", default="auto", help="auto | cuda | mps | cpu")
    parser.add_argument("--overwrite", action="store_true")
    args = parser.parse_args(argv)

    cfg = io.load_capture_config(args.capture)
    limits = cfg.get("depth", {})
    device = None
    for segment in io.segment_names(cfg):
        if args.segments is not None and segment not in args.segments:
            continue
        cap = None
        for model in args.models:
            folder = io.cache_dir(cfg["name"], segment) / f"depth_{model}"
            if folder.is_symlink() and args.overwrite:
                raise SystemExit(f"{folder} is a link to imported data; remove the link before overwriting")
            if (folder / "depth.npy").exists() and not args.overwrite:
                print(f"[{segment}] {folder.name} exists, kept (use --overwrite to redo)")
                continue
            if cap is None:
                cap = io.load_stray(cfg["path"], segment_frames(cfg, segment), name=cfg["name"])
                H, W = cap.rgb_hw
                work_hw = working_hw((H, W))
                store_hw = (work_hw[0] // 2, work_hw[1] // 2)
                K_store = scale_K(cap.K_rgb, store_hw[1] / W, store_hw[0] / H)
            device = device or pick_device(args.device)
            print(f"[{segment}] {model}: {len(cap)} frames, RGB {W}x{H} -> stored {store_hw[1]}x{store_hw[0]} "
                  f"on {device}", flush=True)
            if model == "promptda":
                depth, notes = run_promptda(cap, device, work_hw, store_hw)
            else:
                depth, notes = run_vda(cap, device, store_hw, args.vda_encoder)
            accuracy = depth_sources.accuracy_vs_lidar(
                depth, K_store, cap.depth, cap.K_depth, cap.conf, int(limits.get("min_conf", 2)),
                float(limits.get("max_depth", 4.5)), every=10)
            notes.update(capture=cfg["name"], segment=segment, rgb_resolution_hw=[H, W],
                         vs_lidar_every_10th_frame=accuracy,
                         vs_lidar_note="disagreement with the LiDAR at its confident pixels; "
                                       "a diagnostic, nothing is rescaled")
            depth_sources.save_model_depth(folder, depth, K_store, cap.frame_idx, notes)
            print(f"[{segment}] wrote {folder} (median ratio to LiDAR {accuracy['ratio']})")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
