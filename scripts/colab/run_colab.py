#!/usr/bin/env python
"""Run this repository's GPU jobs on Colab and zip their outputs. Shipped inside ``colab_bundle.zip``.

    python run_colab.py --jobs trackers,depth [--vda-encoder vitb] [--captures C ...]

Run ``setup_colab.py`` first. Jobs, always in this order, each for every capture of the
bundle (or those given with ``--captures``):

    cotracker   scripts/track.py       CoTracker3 tracks for segments that have none yet
    trackers    scripts/track_alt.py   BootsTAPIR and LocoTrack on the CoTracker3 query points
    depth       scripts/infer_depth.py PromptDA and Video Depth Anything

Each job is one process per capture; its output is shown and also written to
``<proj>/logs/``. While a job runs, ``nvidia-smi`` is polled once a second and the highest
"memory used" is recorded. **That number is device-wide**: it is everything on the GPU,
including PyTorch's cached but unused blocks and any other process (for example a notebook
kernel that still holds a model), so it is an upper bound on what the job needs.

Afterwards the outputs are zipped and copied to ``--out`` (a Drive folder):

    dtp_tracks.zip     <capture>/<segment>/tracks_tapir.npz, tracks_locotrack.npz
                       (and tracks.npz where the cotracker job made it)
    dtp_depth.zip      <capture>/<segment>/depth_{promptda,vda}/{depth.npy,K.npy,frame_idx.npy,notes.json}
    colab_report.json  GPU, model-code commits, command, runtime and peak memory of every job

Download the zips and hand them to ``scripts/import_colab.py`` on the local machine.
"""
from __future__ import annotations

import argparse
import hashlib
import json
import os
import platform
import shutil
import subprocess
import sys
import threading
import time
import zipfile
from datetime import datetime, timezone
from pathlib import Path

BUNDLE = Path(__file__).resolve().parent
JOBS = {"cotracker": "track.py", "trackers": "track_alt.py", "depth": "infer_depth.py"}   # in run order
TRACK_FILES = ("tracks_tapir.npz", "tracks_locotrack.npz")
DEPTH_FOLDERS = ("depth_promptda", "depth_vda")
DEPTH_FILES = ("depth.npy", "K.npy", "frame_idx.npy", "notes.json")
MEMORY_NOTE = ("peak_gpu_memory_mib is the highest device-wide 'memory.used' that nvidia-smi "
               "reported while the job ran (polled every second): all processes on the GPU and "
               "PyTorch's cached blocks included, so an upper bound on the job's own need")


def gpu_memory_used_mib() -> int | None:
    """Device-wide used GPU memory in MiB (the largest value if there are several GPUs)."""
    try:
        out = subprocess.run(["nvidia-smi", "--query-gpu=memory.used", "--format=csv,noheader,nounits"],
                             capture_output=True, text=True, timeout=10, check=True).stdout
        return max(int(line) for line in out.split() if line.strip().isdigit())
    except (OSError, subprocess.SubprocessError, ValueError):
        return None


class MemoryPoller:
    """Record the highest ``gpu_memory_used_mib()`` seen between ``start()`` and ``stop()``."""

    def __init__(self, read=gpu_memory_used_mib, interval: float = 1.0):
        self.read, self.interval = read, interval
        self.peak: int | None = None
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._run, daemon=True)

    def _sample(self) -> None:
        value = self.read()
        if value is not None and (self.peak is None or value > self.peak):
            self.peak = value

    def _run(self) -> None:
        while not self._stop.is_set():
            self._sample()
            self._stop.wait(self.interval)

    def start(self) -> "MemoryPoller":
        self._thread.start()
        return self

    def stop(self) -> int | None:
        self._stop.set()
        self._thread.join()
        self._sample()
        return self.peak


def run_job(command: list[str], log: Path, env: dict | None = None) -> dict:
    """Run one command, copying its output to the screen and to ``log``; time it and poll the GPU."""
    log.parent.mkdir(parents=True, exist_ok=True)
    before = gpu_memory_used_mib()
    poller = MemoryPoller().start()
    start = time.time()
    with open(log, "w") as f:
        process = subprocess.Popen(command, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                                   text=True, env=env)
        for line in process.stdout:
            sys.stdout.write(line)
            sys.stdout.flush()
            f.write(line)
        returncode = process.wait()
    return dict(command=command, returncode=returncode, runtime_s=round(time.time() - start, 1),
                gpu_memory_before_mib=before, peak_gpu_memory_mib=poller.stop(), log=str(log))


def is_stub(tracks_file: Path) -> bool:
    import numpy as np
    with np.load(tracks_file, allow_pickle=False) as z:
        return "meta" in z.files and "stub" in json.loads(str(z["meta"]))


def collect(cache: Path, captures: list[str]) -> tuple[list[Path], list[Path]]:
    """``(track files, depth files)`` present under ``cache`` for the given captures."""
    tracks, depth = [], []
    for capture in captures:
        for segment in sorted(p for p in (cache / capture).glob("*") if p.is_dir()):
            tracks += [segment / name for name in TRACK_FILES if (segment / name).is_file()]
            if (segment / "tracks.npz").is_file() and not is_stub(segment / "tracks.npz"):
                tracks.append(segment / "tracks.npz")
            for folder in DEPTH_FOLDERS:
                if (segment / folder / "depth.npy").is_file():
                    depth += [segment / folder / name for name in DEPTH_FILES
                              if (segment / folder / name).is_file()]
    return tracks, depth


def sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with open(path, "rb") as f:
        for block in iter(lambda: f.read(1 << 20), b""):
            digest.update(block)
    return digest.hexdigest()


def write_zip(path: Path, files: list[Path], root: Path, report: Path | None = None) -> None:
    """Zip ``files`` under their path relative to ``root``. ``.npz`` files are already
    compressed and are stored as they are; ``.npy`` arrays are deflated quickly."""
    with zipfile.ZipFile(path, "w", allowZip64=True) as z:
        for file in files:
            stored = file.suffix == ".npz"
            z.write(file, file.relative_to(root).as_posix(),
                    compress_type=zipfile.ZIP_STORED if stored else zipfile.ZIP_DEFLATED,
                    compresslevel=None if stored else 1)
        if report is not None:
            z.write(report, report.name, compress_type=zipfile.ZIP_DEFLATED)


def environment(proj: Path) -> dict:
    """GPU, Python / torch versions and the commits of the model code in use."""
    info = dict(python=platform.python_version(), model_code={})
    try:
        info["gpu"] = subprocess.run(
            ["nvidia-smi", "--query-gpu=name,memory.total", "--format=csv,noheader"],
            capture_output=True, text=True, timeout=10, check=True).stdout.strip()
    except (OSError, subprocess.SubprocessError):
        info["gpu"] = None
    try:
        import torch
        info["torch"] = torch.__version__
    except ImportError:
        info["torch"] = None
    for repo in sorted(p for p in (proj / "third_party").glob("*") if (p / ".git").is_dir()):
        head = subprocess.run(["git", "-C", str(repo), "rev-parse", "HEAD"], capture_output=True, text=True)
        info["model_code"][repo.name] = head.stdout.strip() or None
    return info


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--jobs", default="trackers,depth",
                        help=f"comma list of {', '.join(JOBS)} (default trackers,depth)")
    parser.add_argument("--captures", nargs="+", default=None, help="default: every capture of the bundle")
    parser.add_argument("--vda-encoder", default="vitb", choices=["vits", "vitb", "vitl"],
                        help="Video Depth Anything size (vitl: 6 791 MiB peak in streaming mode, measured)")
    parser.add_argument("--proj", type=Path, default=Path("/content/proj"))
    parser.add_argument("--out", type=Path, default=Path("/content/drive/MyDrive/dtp_colab_out"),
                        help="folder (on Drive) that receives the zips and the report")
    parser.add_argument("--overwrite", action="store_true", help="recompute outputs that already exist")
    args = parser.parse_args(argv)

    wanted = [j.strip() for j in args.jobs.split(",") if j.strip()]
    unknown = sorted(set(wanted) - set(JOBS))
    if unknown:
        raise SystemExit(f"unknown job(s) {unknown}; choose from {list(JOBS)}")
    manifest = json.loads((BUNDLE / "MANIFEST.json").read_text())
    captures = args.captures or manifest["captures"]
    scripts = args.proj / "scripts"
    if not scripts.is_dir():
        raise SystemExit(f"{scripts} not found: run setup_colab.py first")

    env = dict(os.environ, DTP_THIRD_PARTY=str(args.proj / "third_party"))
    records = []
    for job in [j for j in JOBS if j in wanted]:
        for capture in captures:
            command = [sys.executable, str(scripts / JOBS[job]), capture]
            if job == "depth":
                command += ["--vda-encoder", args.vda_encoder]
            if args.overwrite:
                command.append("--overwrite")
            print(f"\n===== {job}: {capture} =====", flush=True)
            record = dict(job=job, capture=capture,
                          **run_job(command, args.proj / "logs" / f"{job}_{capture}.log", env))
            records.append(record)
            peak = record["peak_gpu_memory_mib"]
            print(f"===== {job}: {capture}: exit code {record['returncode']}, {record['runtime_s']} s, "
                  f"peak GPU memory {peak if peak is not None else 'unknown'} MiB (device-wide, nvidia-smi) =====",
                  flush=True)

    local = args.proj / "out"
    local.mkdir(parents=True, exist_ok=True)
    cache = args.proj / "cache"
    tracks, depth = collect(cache, captures)
    report = dict(created_at=datetime.now(timezone.utc).isoformat(), bundle_created_at=manifest["created_at"],
                  captures=captures, environment=environment(args.proj), memory_note=MEMORY_NOTE,
                  jobs=records, archives={})
    report_file = local / "colab_report.json"
    report_file.write_text(json.dumps(report, indent=2) + "\n")   # the copy that goes inside the zips
    for name, files in (("dtp_tracks.zip", tracks), ("dtp_depth.zip", depth)):
        if files:
            print(f"zipping {len(files)} files into {name} ...", flush=True)
            write_zip(local / name, files, cache, report_file)
            report["archives"][name] = dict(sha256=sha256(local / name), bytes=(local / name).stat().st_size,
                                            files=len(files))
    report_file.write_text(json.dumps(report, indent=2) + "\n")
    args.out.mkdir(parents=True, exist_ok=True)
    for name in [*report["archives"], report_file.name]:
        shutil.copy2(local / name, args.out / name)
        print(f"wrote {args.out / name}")

    failed = [f"{r['job']}:{r['capture']}" for r in records if r["returncode"] != 0]
    if failed:
        print("FAILED jobs: " + ", ".join(failed) + f" (logs in {args.proj / 'logs'})")
        return 1
    print("all jobs finished; download the zips above and run scripts/import_colab.py on them")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
