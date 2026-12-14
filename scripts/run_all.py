#!/usr/bin/env python
"""Everything for one or more captures with one command.

    python scripts/run_all.py cap04_tabletop3
    python scripts/run_all.py cap01_14pro cap02_tabletop1 --skip demo
    python scripts/run_all.py cap03_tabletop2 --only pipeline,evaluate
    python scripts/run_all.py cap01_14pro cap04_tabletop3 --dry-run

Steps, in this order (the name in brackets is what ``--skip`` / ``--only`` take):

    run_pipeline      [pipeline]   the default pipeline, one run per capture
    evaluate          [evaluate]   default trajectory vs every reference
    exp_points        [points]     design question (a)
    exp_solvers       [solvers]    design question (b)
    exp_chaining      [chaining]   design question (c)
    failure_analysis  [failure]    tracks or depth?
    exp_depth         [depth]      optional: PromptDA / Video Depth Anything (needs depth_* in the cache)
    exp_trackers      [trackers]   optional: offline CoTracker3 / TAPIR / LocoTrack (needs tracks_*.npz in the cache)
    exp_icp           [icp]        optional: ICP refinement
    analyze_plane_lag [plane_lag]  why table-plane points lag (single-segment tabletop clips with a
                                   `full` segment and raw data in data/; 4 to 6 min per clip)
    make_demo         [demo]       the two demo videos per segment (slow: minutes per segment)
    pool_optional     [pool]       results/_pooled/optional/ and results/_pooled/evaluation.md

Each step is one subprocess (one at a time) with its output in
``results/_logs/run_all_<step>_<capture|all>.log``. Scripts that accept several captures
(evaluate, the three design questions, failure analysis) are called once with all of
them; the design-question scripts then also write ``results/_pooled/design/`` for
exactly the captures given here. The others are called once per capture.

Nothing here needs a GPU. Tracks, pseudo ground truth and model depth must already be in
``cache/<capture>/<segment>/`` (see STATUS.md, "How to add a capture", and
notes/data_and_cache.md). A capture
without ``tracks.npz`` is skipped; a missing optional input (model depth, alternative
tracks, pseudo-GT) skips only the step that needs it, or is noted, and the run goes on.
A failing step does not stop the following ones. The run ends with a summary of what
ran, what was skipped and why, and what failed; the exit status is 1 if anything failed.
"""
from __future__ import annotations

import argparse
import subprocess
import sys
import time
from dataclasses import dataclass
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from dtp import io  # noqa: E402

SCRIPTS = Path(__file__).resolve().parent
ALL = "all"

# (step name, script, takes several captures)
STEPS: tuple[tuple[str, str, bool], ...] = (
    ("pipeline", "run_pipeline.py", False),
    ("evaluate", "evaluate.py", True),
    ("points", "exp_points.py", True),
    ("solvers", "exp_solvers.py", True),
    ("chaining", "exp_chaining.py", True),
    ("failure", "failure_analysis.py", True),
    ("depth", "exp_depth.py", False),
    ("trackers", "exp_trackers.py", False),
    ("icp", "exp_icp.py", False),
    ("plane_lag", "analyze_plane_lag.py", False),
    ("demo", "make_demo.py", False),
    ("pool", "pool_optional.py", True),
)
STEP_NAMES = tuple(name for name, _, _ in STEPS)
MODEL_DEPTH = ("depth_promptda", "depth_vda", "depth_vda_large")
OTHER_TRACKS = ("tracks_cotracker3_offline.npz", "tracks_tapir.npz", "tracks_locotrack.npz",
                "tracks_fromscratch.npz")


@dataclass
class Job:
    """One planned subprocess, or one skipped step with the reason."""

    step: str
    script: str
    captures: tuple[str, ...]            # arguments of the script; () for the pool step
    skip: str = ""                       # non-empty = not run, and why
    status: str = "planned"              # planned | ok | failed | skipped
    seconds: float = 0.0

    @property
    def target(self) -> str:
        return self.captures[0] if len(self.captures) == 1 else ALL

    @property
    def log_name(self) -> str:
        return f"run_all_{self.step}_{self.target}.log"

    @property
    def command(self) -> list[str]:
        return [sys.executable, str(SCRIPTS / self.script), *self.captures]


@dataclass
class CaptureState:
    """What one capture has on disk; everything the plan depends on."""

    name: str
    config: bool = True                              # configs/<name>.json exists
    segments_with_tracks: tuple[str, ...] = ()
    segments_without_tracks: tuple[str, ...] = ()
    segments_without_pseudo_gt: tuple[str, ...] = ()
    model_depth: tuple[str, ...] = ()                # which of MODEL_DEPTH exist in any segment
    other_tracks: tuple[str, ...] = ()               # which of OTHER_TRACKS exist in any segment
    raw_data: bool = True                            # the capture folder (data/<capture>/) exists


def probe(capture: str) -> CaptureState:
    """Look at configs/ and cache/ for one capture (reads names only)."""
    if not (io.CONFIG_DIR / f"{capture}.json").exists():
        return CaptureState(capture, config=False)
    cfg = io.load_capture_config(capture)
    with_tracks, without_tracks, without_pgt = [], [], []
    depth, tracks = set(), set()
    for segment in io.segment_names(cfg):
        cache = io.cache_dir(capture, segment)
        (with_tracks if (cache / "tracks.npz").exists() else without_tracks).append(segment)
        if not any(cache.glob("traj_pgt_*.npz")):
            without_pgt.append(segment)
        depth |= {name for name in MODEL_DEPTH if (cache / name).exists()}
        tracks |= {name for name in OTHER_TRACKS if (cache / name).exists()}
    return CaptureState(capture, True, tuple(with_tracks), tuple(without_tracks),
                        tuple(without_pgt), tuple(sorted(depth)), tuple(sorted(tracks)),
                        Path(cfg["path"]).is_dir())


def selected_steps(only: str | None, skip: str | None) -> list[str]:
    """Step names to run, in the fixed order. Unknown names raise ``ValueError``."""
    def parse(text: str | None) -> list[str]:
        names = [n.strip() for n in (text or "").split(",") if n.strip()]
        unknown = [n for n in names if n not in STEP_NAMES]
        if unknown:
            raise ValueError(f"unknown step(s) {unknown}; choose from {', '.join(STEP_NAMES)}")
        return names
    wanted, dropped = parse(only), parse(skip)
    return [n for n in STEP_NAMES if (not wanted or n in wanted) and n not in dropped]


def plan(states: list[CaptureState], steps: list[str]) -> tuple[list[Job], list[str]]:
    """The jobs for these captures and steps, plus notes for the summary.

    Pure: depends only on the ``CaptureState`` objects, so it can be tested without files.
    """
    jobs: list[Job] = []
    notes: list[str] = []
    usable = [s for s in states if s.config and s.segments_with_tracks]
    for state in states:
        if not state.config:
            notes.append(f"{state.name}: no configs/{state.name}.json; nothing is run for it")
        elif not state.segments_with_tracks:
            notes.append(f"{state.name}: no tracks.npz in any segment's cache (run scripts/track.py "
                         f"{state.name}); nothing is run for it")
        else:
            if state.segments_without_tracks:
                notes.append(f"{state.name}: segment(s) {', '.join(state.segments_without_tracks)} have no "
                             f"tracks.npz and are skipped by every script")
            if state.segments_without_pseudo_gt:
                notes.append(f"{state.name}: no pseudo-GT for segment(s) "
                             f"{', '.join(state.segments_without_pseudo_gt)}; they are evaluated against "
                             f"ARKit only")
    for name, script, several in STEPS:
        if name not in steps:
            continue
        if name == "pool":
            jobs.append(Job(name, script, ()))
        elif several:
            names = tuple(s.name for s in usable)
            jobs.append(Job(name, script, names, skip="" if names else "no capture with tracks"))
        else:
            for state in states:
                reason = ""
                if not state.config:
                    reason = "no config file"
                elif not state.segments_with_tracks:
                    reason = "no tracks.npz in the cache"
                elif name == "depth" and not state.model_depth:
                    reason = f"no model depth ({' / '.join(MODEL_DEPTH)}) in the cache"
                elif name == "plane_lag" and "full" not in state.segments_with_tracks:
                    reason = ("no single `full` segment with tracks: the plane-lag analysis covers "
                              "single-segment tabletop clips with a dominant table plane")
                elif name == "plane_lag" and not state.raw_data:
                    reason = "no raw capture in data/ (the analysis reads the video frames)"
                elif name == "trackers" and not state.other_tracks:
                    reason = "no alternative tracks (tracks_tapir.npz / tracks_locotrack.npz / ...) in the cache"
                jobs.append(Job(name, script, (state.name,), skip=reason))
    for job in jobs:
        if job.skip:
            job.status = "skipped"
    return jobs, notes


def banner(text: str) -> None:
    print(f"\n{'=' * 78}\n{text}\n{'=' * 78}", flush=True)


def run_job(job: Job, log_dir: Path) -> None:
    """Run one job with its output in its own log file; sets the status on the job."""
    log_path = log_dir / job.log_name
    banner(f"[{job.step}] {job.target}: {' '.join(job.command[1:])}\n  log: {log_path}")
    start = time.time()
    with open(log_path, "w") as log:
        log.write(f"$ {' '.join(job.command)}\n\n")
        log.flush()
        code = subprocess.run(job.command, cwd=io.REPO_ROOT, stdout=log, stderr=subprocess.STDOUT).returncode
    job.seconds = time.time() - start
    job.status = "ok" if code == 0 else "failed"
    print(f"  {job.status} in {job.seconds:.0f} s" + ("" if code == 0 else f" (exit status {code})"),
          flush=True)
    if code != 0:
        tail = log_path.read_text().splitlines()[-8:]
        print("  last lines of the log:\n" + "\n".join(f"    {line}" for line in tail), flush=True)


def summary(jobs: list[Job], notes: list[str], dry_run: bool) -> str:
    """The closing screen: one line per job, then notes, then the failures again."""
    lines = ["", "=" * 78, "run_all summary" + (" (dry run: nothing was executed)" if dry_run else ""),
             "=" * 78, f"{'step':<10}{'capture':<18}{'status':<9}{'time':>7}  detail"]
    for job in jobs:
        detail = job.skip if job.skip else (", ".join(job.captures) if len(job.captures) > 1 else "")
        seconds = f"{job.seconds:.0f} s" if job.status in ("ok", "failed") else ""
        status = "would run" if dry_run and job.status == "planned" else job.status
        lines.append(f"{job.step:<10}{job.target:<18}{status:<9}{seconds:>7}  {detail}")
    if notes:
        lines += ["", "notes:"] + [f"  - {note}" for note in notes]
    failed = [job for job in jobs if job.status == "failed"]
    count = lambda status: sum(job.status == status for job in jobs)  # noqa: E731
    lines += ["", f"ran {count('ok') + count('failed')}, ok {count('ok')}, failed {count('failed')}, "
                  f"skipped {count('skipped')}" + (f", would run {count('planned')}" if dry_run else "")]
    lines += [f"FAILED: {job.step} {job.target} (see results/_logs/{job.log_name})" for job in failed]
    return "\n".join(lines)


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("captures", nargs="+", help="capture name(s) (configs/<capture>.json)")
    parser.add_argument("--skip", default=None, help=f"comma list of steps to leave out: {', '.join(STEP_NAMES)}")
    parser.add_argument("--only", default=None, help="comma list of steps to run (same names)")
    parser.add_argument("--dry-run", action="store_true", help="print the plan and the summary, run nothing")
    args = parser.parse_args(argv)
    try:
        steps = selected_steps(args.only, args.skip)
    except ValueError as exc:
        parser.error(str(exc))
    captures = list(dict.fromkeys(args.captures))
    log_dir = io.results_dir("_logs")
    if args.dry_run:
        jobs, notes = plan([probe(c) for c in captures], steps)
        for job in jobs:
            if not job.skip:
                print(f"would run: {' '.join(job.command[1:])}")
        print(summary(jobs, notes, dry_run=True))
        return 0

    log_dir.mkdir(parents=True, exist_ok=True)
    jobs, notes = plan([probe(c) for c in captures], steps)
    for job in jobs:
        if not job.skip:
            run_job(job, log_dir)
    print(summary(jobs, notes, dry_run=False))
    return 1 if any(job.status == "failed" for job in jobs) else 0


if __name__ == "__main__":
    raise SystemExit(main())
