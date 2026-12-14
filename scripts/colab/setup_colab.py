#!/usr/bin/env python
"""Prepare a Colab runtime for this repository's GPU jobs. Shipped inside ``colab_bundle.zip``.

    python setup_colab.py [--drive-name <capture>=<Drive folder> ...] [--proj /content/proj]

Run it from the unpacked bundle (see ``notebooks/colab_gpu_jobs.ipynb``). It builds

    <proj>/{dtp,configs,scripts}                    the repository's code, from the bundle
    <proj>/<capture path of the config>             the Stray Scanner capture, copied from Drive
    <proj>/third_party/<model>                      official model code at pinned commits
    <proj>/cache/<capture>/<segment>/tracks.npz     stub tracks

``<proj>`` plays the role of the repository root.

The stub ``tracks.npz`` files carry only what the bundle has of the CoTracker3 run: the
query points, their start frames and the segment's frame list. That is all
``scripts/track_alt.py`` (which re-tracks the same query points) and
``scripts/infer_depth.py`` (which needs the frame list) read from them. A stub is marked
in its ``meta`` and is never downloaded; a real ``tracks.npz`` is never replaced by one.

A capture is looked up on Drive as the folder ``<drive>/<name>`` or the archive
``<drive>/<name>.zip``, where ``<name>`` is the capture name unless ``--drive-name`` says
otherwise. Every step is skipped when its result is already there, so the script can be
run again after a runtime restart.
"""
from __future__ import annotations

import argparse
import json
import shutil
import subprocess
import sys
import zipfile
from pathlib import Path

import numpy as np

BUNDLE = Path(__file__).resolve().parent
# official model code: name -> (repository, commit). The commits are the ones the cached
# model outputs of this project were produced with.
REPOS = {
    "tapnet": ("https://github.com/google-deepmind/tapnet.git",
               "730cda1c730877cfedbe01bf87fb1cadb78a565d"),
    "LocoTrack": ("https://github.com/KU-CVLAB/LocoTrack.git",
                  "3385a233a270160b253a69050c6a3934527f7775"),
    "PromptDA": ("https://github.com/DepthAnything/PromptDA.git",
                 "9161547ca7151e14fcc8f490ad3cc02fa9437483"),
    "Video-Depth-Anything": ("https://github.com/DepthAnything/Video-Depth-Anything.git",
                             "4f5ae23172ba60fd7bc11ef671cca678842c7072"),
}
# what Colab's image lacks for the model code above, and CoTracker3 (a pip package)
PIP_PACKAGES = [
    "einops", "easydict",
    "git+https://github.com/google-deepmind/einshape.git",
    "git+https://github.com/facebookresearch/co-tracker.git@82e02e80",
]
# model outputs that may sit inside a capture folder on Drive and are not input data
NOT_CAPTURE_DATA = ("pseudo_gt", "depth_promptda", "depth_vda")


def sh(command: list[str]) -> None:
    print("$", " ".join(command), flush=True)
    subprocess.run(command, check=True)


def load_manifest(bundle: Path = BUNDLE) -> dict:
    return json.loads((bundle / "MANIFEST.json").read_text())


def install_code(bundle: Path, proj: Path) -> None:
    """Copy the bundle's ``code/`` into ``proj``, replacing older code but keeping
    ``cache/`` (model outputs of an earlier run in the same runtime)."""
    target = proj
    for part in ("dtp", "scripts", "configs"):
        shutil.rmtree(target / part, ignore_errors=True)
        shutil.copytree(bundle / "code" / part, target / part)
    print(f"code -> {target}")


def clone_models(proj: Path) -> None:
    for name, (url, commit) in REPOS.items():
        folder = proj / "third_party" / name
        if (folder / ".git").is_dir():
            print(f"{name}: already at {folder}")
            continue
        folder.parent.mkdir(parents=True, exist_ok=True)
        sh(["git", "clone", "-q", url, str(folder)])
        sh(["git", "-C", str(folder), "checkout", "-q", commit])


def install_packages() -> None:
    sh([sys.executable, "-m", "pip", "install", "-q", *PIP_PACKAGES])


def parse_drive_names(pairs: list[str], captures: list[str]) -> dict[str, str]:
    """``["capture=folder", ...]`` -> ``{capture: folder}``; captures not named keep their name."""
    names = {capture: capture for capture in captures}
    for pair in pairs:
        capture, sep, folder = pair.partition("=")
        if not sep or not folder or capture not in names:
            raise SystemExit(f"--drive-name {pair!r}: expected <capture>=<Drive folder> with "
                             f"<capture> one of {captures}")
        names[capture] = folder
    return names


def capture_folder(bundle: Path, proj: Path, capture: str) -> Path:
    """Where the capture's config expects the data, with ``proj`` as the repository root."""
    config = json.loads((bundle / "code" / "configs" / f"{capture}.json").read_text())
    relative = Path(config["capture"])
    if relative.is_absolute():
        raise SystemExit(f"configs/{capture}.json has an absolute capture path ({relative}); "
                         f"make it relative to the repository root before bundling")
    return proj / relative


def copy_capture(source: Path, target: Path) -> bool:
    """Copy one Stray Scanner capture (a folder, or ``<source>.zip``) to local disk."""
    if (target / "odometry.csv").is_file():
        print(f"{target}: already there")
        return True
    target.parent.mkdir(parents=True, exist_ok=True)
    archive = source.with_name(source.name + ".zip")
    if (source / "odometry.csv").is_file():
        print(f"copy {source} -> {target}", flush=True)
        shutil.copytree(source, target, ignore=shutil.ignore_patterns(*NOT_CAPTURE_DATA))
        return True
    if archive.is_file():
        print(f"unzip {archive} -> {target}", flush=True)
        scratch = target.with_name("_unzip_" + target.name)
        shutil.rmtree(scratch, ignore_errors=True)
        scratch.mkdir(parents=True)
        with zipfile.ZipFile(archive) as z:
            z.extractall(scratch)
        roots = sorted(p.parent for p in scratch.rglob("odometry.csv"))
        if roots:
            shutil.move(str(roots[0]), str(target))
        shutil.rmtree(scratch, ignore_errors=True)
        return bool(roots)
    return False


def write_stubs(bundle: Path, proj: Path) -> list[Path]:
    """Write the stub ``tracks.npz`` of every segment that has a query set in the bundle."""
    written = []
    for entry in load_manifest(bundle)["segments"]:
        if entry["queries"] is None:
            continue
        out = proj / "cache" / entry["capture"] / entry["segment"] / "tracks.npz"
        if out.is_file() and not is_stub(out):
            print(f"{out}: real tracks, kept")
            continue
        with np.load(bundle / entry["queries"], allow_pickle=False) as z:
            uv_query = z["uv_query"].astype(np.float32)
            start = z["query_frame"].astype(np.int64)
            frame_idx = z["frame_idx"].astype(np.int64)
        n, p = len(frame_idx), len(start)
        started = np.arange(n)[:, None] >= start[None]
        out.parent.mkdir(parents=True, exist_ok=True)
        np.savez_compressed(
            out, uv=np.broadcast_to(uv_query[None], (n, p, 2)), vis=started,
            conf=started.astype(np.float32), query_frame=start, frame_idx=frame_idx,
            meta=json.dumps(dict(stub="query points of the CoTracker3 run only; not real tracks")))
        written.append(out)
        print(f"stub {out}: {p} query points, {n} frames")
    return written


def is_stub(tracks_file: Path) -> bool:
    with np.load(tracks_file, allow_pickle=False) as z:
        return "meta" in z.files and "stub" in json.loads(str(z["meta"]))


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--proj", type=Path, default=Path("/content/proj"),
                        help="working folder on the runtime's local disk")
    parser.add_argument("--drive", type=Path, default=Path("/content/drive/MyDrive"),
                        help="mounted Drive folder that holds the captures")
    parser.add_argument("--drive-name", action="append", default=[], metavar="CAPTURE=FOLDER",
                        help="Drive folder (or .zip stem) of a capture when it is not the capture name")
    parser.add_argument("--skip-models", action="store_true", help="do not clone model code / pip install")
    parser.add_argument("--skip-data", action="store_true", help="do not copy captures from Drive")
    args = parser.parse_args(argv)

    captures = load_manifest()["captures"]
    drive_names = parse_drive_names(args.drive_name, captures)
    for folder in (args.proj, args.proj / "third_party", args.proj / "logs"):
        folder.mkdir(parents=True, exist_ok=True)
    install_code(BUNDLE, args.proj)
    if not args.skip_models:
        clone_models(args.proj)
        install_packages()
    missing = []
    if not args.skip_data:
        if not args.drive.is_dir():
            raise SystemExit(f"{args.drive} not found: mount Google Drive first "
                             f"(after a runtime restart the mount has to be confirmed again)")
        for capture in captures:
            if not copy_capture(args.drive / drive_names[capture], capture_folder(BUNDLE, args.proj, capture)):
                missing.append(f"{capture} (looked for {args.drive / drive_names[capture]} and its .zip)")
    write_stubs(BUNDLE, args.proj)
    if missing:
        print("NOT FOUND on Drive: " + "; ".join(missing))
        return 1
    print("setup done")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
