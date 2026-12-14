#!/usr/bin/env python
"""Track the CoTracker3 query points again with BootsTAPIR and/or LocoTrack.

    python scripts/track_alt.py <capture> [--trackers tapir locotrack] [--segments S ...]

For every segment that has ``cache/<capture>/<segment>/tracks.npz`` (the CoTracker3
tracks) this writes ``tracks_tapir.npz`` / ``tracks_locotrack.npz`` next to it: the same
query points tracked by the other model (offline, 256x256; see ``dtp.trackers``). An
existing file is kept unless ``--overwrite`` is given. Compare them with
``scripts/exp_trackers.py <capture>``.

Needs torch and the official tracker code in ``<repo>/third_party/tapnet`` and
``<repo>/third_party/LocoTrack`` (or ``$DTP_THIRD_PARTY``); checkpoints are downloaded
into ``$DTP_CKPT_DIR`` when missing. Expect a few minutes per tracker and 450-frame
segment on an Apple-silicon laptop and about 5-7 GB of GPU memory.
"""
from __future__ import annotations

import argparse
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from dtp import io, trackers  # noqa: E402
from dtp.tracks import load_tracks, save_tracks  # noqa: E402


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("capture", help="capture name (configs/<capture>.json)")
    parser.add_argument("--trackers", nargs="+", default=sorted(trackers.TRACKERS),
                        choices=sorted(trackers.TRACKERS))
    parser.add_argument("--segments", nargs="+", default=None, help="default: every segment")
    parser.add_argument("--device", default="auto", help="auto | cuda | mps | cpu")
    parser.add_argument("--overwrite", action="store_true")
    args = parser.parse_args(argv)

    cfg = io.load_capture_config(args.capture)
    for segment in io.segment_names(cfg):
        if args.segments is not None and segment not in args.segments:
            continue
        folder = io.cache_dir(cfg["name"], segment)
        if not (folder / "tracks.npz").is_file():
            print(f"[{segment}] skipped: no CoTracker3 tracks at {folder / 'tracks.npz'} "
                  f"(run scripts/track.py {cfg['name']} first)")
            continue
        reference = load_tracks(folder / "tracks.npz")
        uv_query, query_frame = trackers.query_set(reference)
        rgb = None
        for name in args.trackers:
            out = folder / f"tracks_{name}.npz"
            if out.is_file() and not args.overwrite:
                print(f"[{segment}] {out.name} exists, kept (use --overwrite to redo)")
                continue
            if rgb is None:
                rgb = io.load_stray(cfg["path"], reference.frame_idx, name=cfg["name"]).rgb
            print(f"[{segment}] tracking {reference.n_points} query points with {name} ...", flush=True)
            tracks = trackers.track_queries(rgb, uv_query, query_frame, name, args.device,
                                            reference.frame_idx)
            save_tracks(out, tracks)
            print(f"[{segment}] wrote {out}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
