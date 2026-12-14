#!/usr/bin/env python
"""Pack what a Colab GPU runtime needs to run this repository's heavy models.

    python scripts/make_colab_bundle.py <capture> [<capture> ...] [--out FILE]

Writes ``colab_bundle.zip`` (default: at the repository root; small, not committed) with

    MANIFEST.json                    captures, segments, sha256 of every source tracks.npz
    setup_colab.py, run_colab.py     copies of scripts/colab/*.py (see their docstrings)
    code/dtp/                        the package
    code/configs/                    default.json and the named captures' configs
    code/scripts/                    track.py, track_alt.py, infer_depth.py
    queries/<capture>__<segment>.npz the query set of the segment's CoTracker3 tracks

A query set is ``uv_query`` (P,2), ``query_frame`` (P,) and ``frame_idx`` (N,) taken from
``cache/<capture>/<segment>/tracks.npz``: where and when each track started, and which
frames the segment has. It is a few hundred kilobytes, where the tracks are tens of
megabytes, and it is all the alternative trackers and the depth models need. A segment
without tracks is still listed (``"queries": null``); on Colab the ``cotracker`` job of
``run_colab.py`` can then compute its tracks.

The captures themselves (``rgb.mp4``, ``depth/``, ...) are not in the bundle: upload them
to Google Drive. The whole procedure is in ``notes/colab.md``.
"""
from __future__ import annotations

import argparse
import hashlib
import io as bytes_io
import json
import sys
import zipfile
from datetime import datetime, timezone
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import numpy as np  # noqa: E402

from dtp import io  # noqa: E402
from dtp.tracks import load_tracks  # noqa: E402

COLAB_SCRIPTS = ("setup_colab.py", "run_colab.py")          # from scripts/colab/, to the bundle root
JOB_SCRIPTS = ("track.py", "track_alt.py", "infer_depth.py")  # from scripts/


def sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with open(path, "rb") as f:
        for block in iter(lambda: f.read(1 << 20), b""):
            digest.update(block)
    return digest.hexdigest()


def query_arrays(tracks_file: Path) -> dict[str, np.ndarray]:
    """The query set of a ``tracks.npz``: each point's pixel at its start frame, the start
    frames, and the segment's global frame indices."""
    tracks = load_tracks(tracks_file)
    if "stub" in tracks.meta:
        raise ValueError(f"{tracks_file} is a stub written by setup_colab.py, not real tracks")
    start = tracks.query_frame
    return dict(uv_query=tracks.uv[start, np.arange(tracks.n_points)], query_frame=start,
                frame_idx=tracks.frame_idx)


def build_bundle(captures: list[str], out: Path, cache_root: Path | None = None,
                 config_dir: Path | None = None) -> dict:
    """Write the bundle for ``captures`` to ``out`` and return its manifest."""
    cache_root = cache_root or io.REPO_ROOT / "cache"
    config_dir = config_dir or io.CONFIG_DIR
    scripts = io.REPO_ROOT / "scripts"
    manifest = dict(created_at=datetime.now(timezone.utc).isoformat(), captures=list(captures),
                    segments=[], code={})
    out.parent.mkdir(parents=True, exist_ok=True)
    with zipfile.ZipFile(out, "w", zipfile.ZIP_DEFLATED) as z:
        def add(source: Path, name: str) -> None:
            z.write(source, name)
            manifest["code"][name] = sha256(source)

        for name in COLAB_SCRIPTS:
            add(scripts / "colab" / name, name)
        for name in JOB_SCRIPTS:
            add(scripts / name, f"code/scripts/{name}")
        for module in sorted((io.REPO_ROOT / "dtp").glob("*.py")):
            add(module, f"code/dtp/{module.name}")
        add(io.CONFIG_DIR / "default.json", "code/configs/default.json")
        for capture in captures:
            cfg = io.load_capture_config(config_dir / f"{capture}.json")
            add(config_dir / f"{capture}.json", f"code/configs/{capture}.json")
            for segment in io.segment_names(cfg):
                tracks_file = cache_root / capture / segment / "tracks.npz"
                entry = dict(capture=capture, segment=segment, queries=None)
                if tracks_file.is_file():
                    arrays = query_arrays(tracks_file)
                    entry.update(queries=f"queries/{capture}__{segment}.npz",
                                 points=int(len(arrays["query_frame"])),
                                 frames=int(len(arrays["frame_idx"])),
                                 tracks_sha256=sha256(tracks_file))
                    buffer = bytes_io.BytesIO()
                    np.savez_compressed(buffer, **arrays)
                    z.writestr(entry["queries"], buffer.getvalue())
                manifest["segments"].append(entry)
        z.writestr("MANIFEST.json", json.dumps(manifest, indent=2) + "\n")
    return manifest


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("captures", nargs="+", help="capture name(s) (configs/<capture>.json)")
    parser.add_argument("--out", type=Path, default=io.REPO_ROOT / "colab_bundle.zip")
    args = parser.parse_args(argv)

    manifest = build_bundle(args.captures, args.out)
    for entry in manifest["segments"]:
        where = f"{entry['capture']}/{entry['segment']}"
        if entry["queries"] is None:
            print(f"[{where}] no CoTracker3 tracks in the cache: no query set "
                  f"(run scripts/track.py locally, or the cotracker job on Colab)")
        else:
            print(f"[{where}] {entry['points']} query points, {entry['frames']} frames")
    print(f"wrote {args.out} ({args.out.stat().st_size / 1e6:.1f} MB, {len(manifest['code'])} code files)")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
