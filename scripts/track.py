#!/usr/bin/env python
"""Track points with CoTracker3 for every segment of a capture (needed for a NEW capture).

    python scripts/track.py <capture> [--segment S]

Writes ``cache/<capture>/<segment>/tracks.npz`` with the settings used for the existing
cached tracks (1500 Shi-Tomasi-per-grid-cell query points on valid depth, online
CoTracker3 at 512 px, re-seeding every 30 frames up to 3000 points). An existing file is
kept unless ``--overwrite`` is given.

Needs torch, the ``cotracker`` package and the ``scaled_online.pth`` checkpoint (looked
up in ``$DTP_CKPT_DIR``, default ``<repo>/third_party/checkpoints``, downloaded if
missing). It runs on CUDA, Apple MPS or CPU; expect roughly 15 minutes per 450-frame
segment on an Apple-silicon laptop.
"""
from __future__ import annotations

import argparse
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from dtp import io  # noqa: E402
from dtp.tracks import save_tracks  # noqa: E402


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("capture", help="capture name (configs/<capture>.json)")
    parser.add_argument("--segment", default=None, help="one segment (default: all)")
    parser.add_argument("--n-points", type=int, default=1500, help="query points on the first frame")
    parser.add_argument("--max-points", type=int, default=3000, help="cap including re-seeded points")
    parser.add_argument("--reseed-every", type=int, default=30, help="frames between re-seeds (0 = off)")
    parser.add_argument("--resize-long", type=int, default=512, help="long side of the network input")
    parser.add_argument("--device", default="auto", help="auto | cuda | mps | cpu")
    parser.add_argument("--overwrite", action="store_true", help="replace an existing tracks.npz")
    args = parser.parse_args(argv)

    from dtp.tracking import track_segment  # imported late: --help must not need torch

    cfg = io.load_capture_config(args.capture)
    limits = cfg.get("depth", {})
    for segment in [args.segment] if args.segment else io.segment_names(cfg):
        out = io.cache_dir(cfg["name"], segment) / "tracks.npz"
        if out.exists() and not args.overwrite:
            print(f"[{segment}] {out} exists; use --overwrite to recompute")
            continue
        frames = io.segment_frames(cfg, segment)
        cap = io.load_stray(cfg["path"], frames, name=cfg["name"])
        tracks = track_segment(cap.rgb, cap.depth, cap.conf, cap.K_rgb, cap.K_depth,
                               n_points=args.n_points, reseed_every=args.reseed_every,
                               resize_long=args.resize_long, max_points=args.max_points,
                               edge_px=limits.get("edge_px", 2),
                               max_depth=limits.get("max_depth", 4.5), device=args.device)
        tracks.frame_idx = frames
        tracks.meta.update(capture=cfg["name"], segment=segment)
        save_tracks(out, tracks)
        print(f"[{segment}] {tracks.n_points} points over {tracks.n_frames} frames -> {out}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
