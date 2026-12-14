#!/usr/bin/env python
"""Bring model outputs computed on Colab into ``cache/``, after checking them.

    python scripts/import_colab.py <zip> [<zip> ...] [--overwrite] [--dry-run]

Takes the archives that ``run_colab.py`` (``dtp_tracks.zip``, ``dtp_depth.zip``) and
``notebooks/colab_pseudogt.ipynb`` (``dtp_pgt_<capture>.zip``) write. Inside an archive an
item is recognised by its name and its two parent folders ``<capture>/<segment>/``:

    tracks_<tracker>.npz   another tracker's tracks of the CoTracker3 query points
    tracks.npz             CoTracker3 tracks computed on Colab (never a stub)
    depth_<model>/         depth.npy, K.npy, frame_idx.npy, notes.json
    traj_pgt_<model>.npz   pseudo-GT poses

Each archive is unpacked into a fresh temporary folder and every item is checked before
anything is moved:

* tracker files: same frames, same query frames and same query pixels as the local
  ``cache/<capture>/<segment>/tracks.npz`` (which must exist);
* ``tracks.npz``: well-formed, and its frames are those of the segment in the capture config;
* depth folders: ``frame_idx`` equal to the frames of the segment's tracks (of the capture
  config if there are no tracks), one float depth map and one 3x3 K per frame, finite,
  non-negative, not empty;
* pose files: ``T_wc`` (M,4,4) finite with last row 0 0 0 1 and orthonormal rotations
  (within 1e-6), ``frame_idx`` (M,) increasing and inside the segment, ``metric`` present.

Items that pass are moved to ``cache/<capture>/<segment>/``. An item that is already there
is left alone and reported unless ``--overwrite`` is given. What was imported, rejected or
refused is appended, with the sha256 of the archive and of every small file, to
``cache/PROVENANCE_colab.json``. The exit code is 1 if anything was rejected or refused.
"""
from __future__ import annotations

import argparse
import hashlib
import json
import shutil
import sys
import tempfile
import zipfile
from datetime import datetime, timezone
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import numpy as np  # noqa: E402

from dtp import io  # noqa: E402
from dtp.tracks import load_tracks  # noqa: E402

DEPTH_FILES = ("depth.npy", "K.npy", "frame_idx.npy")
ORTHONORMAL_TOL = 1e-6
QUERY_TOL_PX = 1e-3


def sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with open(path, "rb") as f:
        for block in iter(lambda: f.read(1 << 20), b""):
            digest.update(block)
    return digest.hexdigest()


# ------------------------------------------------------------------ unpacking
def unpack(archive: Path, folder: Path) -> None:
    """Extract ``archive`` into ``folder``, refusing members that would land outside it."""
    with zipfile.ZipFile(archive) as z:
        for member in z.namelist():
            parts = Path(member).parts
            if Path(member).is_absolute() or ".." in parts:
                raise ValueError(f"{archive.name}: unsafe member path {member!r}")
        z.extractall(folder)


def find_items(folder: Path) -> list[tuple[str, str, Path]]:
    """``(capture, segment, path)`` of every recognised item under ``folder``."""
    items = []
    for path in sorted(folder.rglob("*")):
        relative = path.relative_to(folder).parts
        if len(relative) < 3 or path.name.startswith("."):
            continue
        is_file_item = path.is_file() and path.suffix == ".npz" and (
            path.name == "tracks.npz" or path.name.startswith(("tracks_", "traj_pgt_")))
        is_depth_item = path.is_dir() and path.name.startswith("depth_")
        if is_file_item or is_depth_item:
            items.append((relative[-3], relative[-2], path))
    return items


# ------------------------------------------------------------------ checks
def segment_frames(capture: str, segment: str, config_dir: Path) -> np.ndarray | None:
    """Frames of the segment according to the capture config; None if there is no such config."""
    config = config_dir / f"{capture}.json"
    if not config.is_file():
        return None
    cfg = io.load_capture_config(config)
    return io.segment_frames(cfg, segment) if segment in cfg["segments"] else None


def check_alt_tracks(candidate: Path, reference: Path) -> str | None:
    """Why ``candidate`` is not the local CoTracker3 query points tracked by another model."""
    if not reference.is_file():
        return f"no local {reference.name} for this segment to check the query points against"
    try:
        new, old = load_tracks(candidate), load_tracks(reference)
    except (OSError, ValueError, KeyError) as exc:
        return f"unreadable ({exc})"
    if "stub" in new.meta:
        return "a stub written by setup_colab.py, not tracks"
    if new.uv.shape != old.uv.shape:
        return f"shape {new.uv.shape} differs from the local tracks {old.uv.shape}"
    if not np.array_equal(new.frame_idx, old.frame_idx):
        return "frames differ from the local tracks.npz"
    if not np.array_equal(new.query_frame, old.query_frame):
        return "query frames differ from the local tracks.npz"
    start, points = old.query_frame, np.arange(old.n_points)
    worst = float(np.abs(new.uv[start, points] - old.uv[start, points]).max(initial=0.0))
    if not worst <= QUERY_TOL_PX:
        return f"query pixels differ from the local tracks.npz (by up to {worst:.3g} px)"
    if not (np.isfinite(new.uv).all() and np.isfinite(new.conf).all()):
        return "non-finite values"
    return None


def check_new_tracks(candidate: Path, frames: np.ndarray | None) -> str | None:
    """Why ``candidate`` is not a usable CoTracker3 ``tracks.npz`` for the segment."""
    try:
        tracks = load_tracks(candidate)
    except (OSError, ValueError, KeyError) as exc:
        return f"unreadable ({exc})"
    if "stub" in tracks.meta:
        return "a stub written by setup_colab.py, not tracks"
    if frames is None:
        return "no capture config with this segment to check the frames against"
    if not np.array_equal(tracks.frame_idx, frames):
        return "frames differ from the segment in the capture config"
    if not np.isfinite(tracks.uv).all() or tracks.n_points == 0:
        return "non-finite pixel coordinates or no points"
    return None


def check_depth(folder: Path, frames: np.ndarray | None, source: str) -> str | None:
    """Why ``folder`` is not a usable model-depth folder for frames ``frames``."""
    missing = [name for name in DEPTH_FILES if not (folder / name).is_file()]
    if missing:
        return f"missing {', '.join(missing)}"
    if frames is None:
        return "no local tracks.npz and no capture config to check the frames against"
    try:
        depth = np.load(folder / "depth.npy", mmap_mode="r")
        K, frame_idx = np.load(folder / "K.npy"), np.load(folder / "frame_idx.npy")
    except (OSError, ValueError) as exc:
        return f"unreadable ({exc})"
    if frame_idx.shape != frames.shape or not np.array_equal(frame_idx, frames):
        return f"frame_idx differs from the frames of {source}"
    if depth.ndim != 3 or len(depth) != len(frames) or min(depth.shape[1:]) < 2:
        return f"depth has shape {depth.shape}, expected ({len(frames)}, h, w)"
    if depth.dtype.kind != "f":
        return f"depth has dtype {depth.dtype}, expected a float type"
    if K.shape != (len(frames), 3, 3) or not np.isfinite(K).all() or not (K[:, [0, 1], [0, 1]] > 0).all():
        return f"K must be finite, shape ({len(frames)}, 3, 3), with positive focal lengths"
    sample = np.asarray(depth[::max(1, len(depth) // 20)], dtype=np.float32)   # about 20 frames
    if not np.isfinite(sample).all() or (sample < 0).any():
        return "depth has non-finite or negative values"
    if not (sample > 0).any():
        return "depth is zero everywhere"
    return None


def orthonormality_error(T: np.ndarray) -> float:
    """Largest entry of ``|R^T R - I|`` over all poses."""
    R = T[:, :3, :3]
    return float(np.abs(np.transpose(R, (0, 2, 1)) @ R - np.eye(3)).max(initial=0.0))


def check_poses(candidate: Path, frames: np.ndarray | None) -> str | None:
    """Why ``candidate`` is not a usable ``traj_pgt_*.npz`` reference."""
    try:
        with np.load(candidate, allow_pickle=False) as z:
            if not {"T_wc", "frame_idx", "metric"} <= set(z.files):
                return "needs the arrays T_wc, frame_idx and metric"
            T, frame_idx = z["T_wc"], z["frame_idx"]
    except (OSError, ValueError) as exc:
        return f"unreadable ({exc})"
    if T.ndim != 3 or T.shape[1:] != (4, 4) or len(T) < 2 or frame_idx.shape != (len(T),):
        return f"T_wc {T.shape} / frame_idx {frame_idx.shape}: expected (M,4,4) and (M,) with M >= 2"
    if not np.isfinite(T).all():
        return "non-finite poses"
    if not np.array_equal(T[:, 3], np.tile([0.0, 0.0, 0.0, 1.0], (len(T), 1))):
        return "last row of a pose is not 0 0 0 1"
    error = orthonormality_error(T)
    if error > ORTHONORMAL_TOL or (np.linalg.det(T[:, :3, :3]) <= 0).any():
        return (f"rotations are not orthonormal (|R^T R - I| up to {error:.2g}, limit {ORTHONORMAL_TOL:g}); "
                f"project them onto rotations first, as notebooks/colab_pseudogt.ipynb does")
    if frame_idx.dtype.kind not in "iu" or (np.diff(frame_idx) <= 0).any():
        return "frame_idx must be increasing integers"
    if frames is not None and not np.isin(frame_idx, frames).all():
        return "frame_idx has frames outside the segment of the capture config"
    return None


def check_item(path: Path, target: Path, frames: np.ndarray | None, staged_tracks: Path | None) -> str | None:
    """Dispatch to the check for this kind of item. ``target`` is its segment's cache folder."""
    if path.is_dir():
        local = target / "tracks.npz" if (target / "tracks.npz").is_file() else staged_tracks
        if local is not None:
            with np.load(local, allow_pickle=False) as z:
                return check_depth(path, np.asarray(z["frame_idx"], np.int64), "tracks.npz")
        return check_depth(path, frames, "the capture config")
    if path.name == "tracks.npz":
        return check_new_tracks(path, frames)
    if path.name.startswith("tracks_"):
        return check_alt_tracks(path, target / "tracks.npz")
    return check_poses(path, frames)


# ------------------------------------------------------------------ moving
def describe(path: Path) -> dict:
    """Hashes of a file, or of the small files of a depth folder (``depth.npy``: size only)."""
    if path.is_file():
        return dict(sha256=sha256(path), bytes=path.stat().st_size)
    record = {}
    for file in sorted(p for p in path.iterdir() if p.is_file()):
        size = file.stat().st_size
        record[file.name] = dict(bytes=size) if file.name == "depth.npy" else dict(sha256=sha256(file), bytes=size)
    return record


def remove(path: Path) -> None:
    if path.is_symlink() or path.is_file():
        path.unlink()            # a link to imported data: only the link goes
    elif path.is_dir():
        shutil.rmtree(path)


def import_archive(archive: Path, cache_root: Path | None = None, config_dir: Path | None = None,
                   overwrite: bool = False, dry_run: bool = False) -> dict:
    """Check and import one archive; returns its provenance record."""
    cache_root = cache_root or io.REPO_ROOT / "cache"
    config_dir = config_dir or io.CONFIG_DIR
    cache_root.mkdir(parents=True, exist_ok=True)
    record = dict(archive=archive.name, sha256=sha256(archive), bytes=archive.stat().st_size,
                  imported_at=datetime.now(timezone.utc).isoformat(), dry_run=dry_run,
                  imported={}, rejected={}, refused={})
    # next to the cache, so that moving a large depth folder is a rename, not a copy
    scratch = Path(tempfile.mkdtemp(prefix="_import_colab_", dir=cache_root))
    try:
        unpack(archive, scratch)
        reports = sorted(scratch.rglob("colab_report.json"))
        if reports:
            record["colab_report"] = json.loads(reports[0].read_text())
        items = find_items(scratch)
        staged = {(c, s): p for c, s, p in items if p.name == "tracks.npz"}
        # tracks.npz first: tracker files and depth folders of the same archive are checked against it
        for capture, segment, path in sorted(items, key=lambda item: item[2].name != "tracks.npz"):
            key = f"{capture}/{segment}/{path.name}"
            target = cache_root / capture / segment
            problem = check_item(path, target, segment_frames(capture, segment, config_dir),
                                 staged.get((capture, segment)))
            destination = target / path.name
            if problem:
                record["rejected"][key] = problem
            elif (destination.exists() or destination.is_symlink()) and not overwrite:
                record["refused"][key] = "already in the cache (use --overwrite to replace it)"
            else:
                record["imported"][key] = describe(path)
                if not dry_run:
                    target.mkdir(parents=True, exist_ok=True)
                    remove(destination)
                    shutil.move(str(path), str(destination))
        if not items:
            record["rejected"][archive.name] = "no <capture>/<segment>/ item recognised in the archive"
    finally:
        shutil.rmtree(scratch, ignore_errors=True)
    return record


def append_provenance(cache_root: Path, records: list[dict]) -> Path:
    """Add the records to the ``imports`` list of ``cache/PROVENANCE_colab.json``."""
    path = cache_root / "PROVENANCE_colab.json"
    provenance = json.loads(path.read_text()) if path.is_file() else {}
    provenance.setdefault("imports", []).extend(records)
    path.write_text(json.dumps(provenance, indent=1) + "\n")
    return path


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("archives", nargs="+", type=Path, help="zip file(s) downloaded from Colab")
    parser.add_argument("--overwrite", action="store_true", help="replace items already in the cache")
    parser.add_argument("--dry-run", action="store_true", help="check only; move and record nothing")
    parser.add_argument("--cache-root", type=Path, default=io.REPO_ROOT / "cache", help=argparse.SUPPRESS)
    args = parser.parse_args(argv)

    records, clean = [], True
    for archive in args.archives:
        if not archive.is_file():
            raise SystemExit(f"archive not found: {archive}")
        record = import_archive(archive, args.cache_root, overwrite=args.overwrite, dry_run=args.dry_run)
        records.append(record)
        verb = "would import" if args.dry_run else "imported"
        print(f"{archive.name}: {verb} {len(record['imported'])}, rejected {len(record['rejected'])}, "
              f"refused {len(record['refused'])}")
        for kind in ("imported", "rejected", "refused"):
            for key, value in record[kind].items():
                print(f"  {kind:9s}{key}" + ("" if kind == "imported" else f": {value}"))
        clean &= not (record["rejected"] or record["refused"])
    if not args.dry_run:
        print(f"recorded in {append_provenance(args.cache_root, records)}")
    return 0 if clean else 1


if __name__ == "__main__":
    raise SystemExit(main())
