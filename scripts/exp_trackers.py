#!/usr/bin/env python
"""Optional item: other point trackers (BootsTAPIR, LocoTrack) against CoTracker3.

    python scripts/exp_trackers.py cap01_14pro [--segments easy hard]

The default pipeline is run once per tracks file in ``cache/<capture>/<segment>/``; only
the tracks change. Variants:

    cotracker3          tracks.npz                     CoTracker3, online (causal), 384x512:
                                                       the pipeline default
    cotracker3_offline  tracks_cotracker3_offline.npz  CoTracker3, offline (whole clip in one
                                                       pass, forward from the query frame), 384x512
    tapir               tracks_tapir.npz               BootsTAPIR, offline (bidirectional), 256x256
    locotrack           tracks_locotrack.npz           LocoTrack-B, offline (bidirectional), 256x256

These four follow the same query points. One more row is kept apart from them:

    cotracker3_fromscratch  tracks_fromscratch.npz     CoTracker3 online, re-tracked from scratch
                                                       with ``scripts/track.py``: its own query
                                                       points, so not the same points as the others

The first, third and fourth were declared before any result was seen; the offline
CoTracker3 run and the from-scratch run were added after the first comparison, to
separate "which model" from "online or offline" and to exercise ``scripts/track.py``.
A tracks file that is not in the cache is left out (import with
``scripts/import_colab.py`` or compute with ``scripts/track_alt.py``).
``--tracks name=file.npz`` adds or replaces a variant.

Besides the pose metrics, each run reports track statistics that need no reference:
visible tracks per frame, points that survive the filters per frame, track length, and
the RANSAC inlier ratio. Writes ``results/<capture>/optional/trackers.csv``,
``trackers.md`` and ``trackers.png``.
"""
from __future__ import annotations

import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import numpy as np  # noqa: E402

import optional_common as oc  # noqa: E402
from dtp import io  # noqa: E402
from dtp.pipeline import Result, load_references, load_segment, run_on_data  # noqa: E402
from dtp.tracks import Tracks  # noqa: E402

BASELINE = "cotracker3"
OFFLINE = ("cotracker3_offline", "tapir", "locotrack")      # same mode: the like-for-like group
VARIANTS = {BASELINE: "tracks.npz", "cotracker3_offline": "tracks_cotracker3_offline.npz",
            "tapir": "tracks_tapir.npz", "locotrack": "tracks_locotrack.npz"}
# The baseline's tracker and mode with its own query points: reported apart from the
# same-point variants and never counted in the wins / losses.
FROM_SCRATCH = "cotracker3_fromscratch"
FROM_SCRATCH_FILE = "tracks_fromscratch.npz"
FROM_SCRATCH_LABEL = ("cotracker3 online, re-tracked from scratch with scripts/track.py "
                      "(different query points)")


def track_statistics(tracks: Tracks, result: Result) -> dict:
    """Reference-free numbers about a set of tracks and what the pipeline made of them.

    ``visible``: tracks the tracker calls visible in a frame. ``usable``: observations
    that pass every point filter (they have depth, confidence, are off depth edges).
    ``track_length``: number of frames a track is visible. ``shared``: points usable in
    both frames of a solved pair; ``inlier_ratio``: the share RANSAC keeps of those.
    """
    visible = tracks.vis.sum(axis=1)
    usable = result.valid.sum(axis=1)
    length = tracks.vis.sum(axis=0)
    solved = [p for p in result.info["pairs"] if not p["failed"]]
    return dict(n_tracks=tracks.n_points,
                visible_median=float(np.median(visible)), visible_min=int(visible.min()),
                usable_median=float(np.median(usable)), usable_min=int(usable.min()),
                track_length_median=float(np.median(length)), track_length_mean=float(length.mean()),
                visible_share=float(tracks.vis.mean()),
                shared_median=float(np.median([p["n_points"] for p in solved])) if solved else None,
                inlier_ratio_median=float(np.median([p["inlier_ratio"] for p in solved])) if solved else None,
                residual_median_mm=float(1000.0 * np.median([p["residual_median"] for p in solved]))
                if solved else None)


def run_segment(capture: str, segment: str, variants: dict[str, str]) -> list[dict]:
    rows, refs = [], None
    for name, file_name in variants.items():
        try:
            data = load_segment(capture, segment, {"tracks": file_name})
        except FileNotFoundError:
            if name != FROM_SCRATCH:              # expected to exist for few captures only
                print(f"[{segment}] {name} skipped: {file_name} is not in {io.cache_dir(capture, segment)}")
            continue
        refs = refs or load_references(capture, segment, data)
        result = run_on_data(data)
        row = dict(segment=segment, variant=name, tracks_file=file_name,
                   **oc.pose_columns(result, refs), failed_pairs=result.info["n_failed_pairs"],
                   median_inliers=result.info["median_inliers"], **track_statistics(data.tracks, result))
        rows.append(row)
        print(f"[{segment}] {name}: ATE pgt {oc.fmt(row['ate_pgt_cm'])} cm, ATE ARKit SE3 "
              f"{oc.fmt(row['ate_arkit_se3_cm'])} cm, usable points/frame {row['usable_median']:.0f}")
    return rows


POSE_COLUMNS = [
    ("segment", "segment", 0), ("variant", "tracker", 0), ("ate_pgt_cm", "ATE pgt Sim3 cm", 2),
    ("rpe_step_cm", "RPE step cm", 2), ("rpe_step_deg", "RPE step deg", 3),
    ("rpe_1s_cm", "RPE 1 s cm", 2), ("rpe_1s_deg", "RPE 1 s deg", 3),
    ("ate_arkit_se3_cm", "ATE ARKit SE3 cm", 2), ("ate_arkit_sim3_cm", "ATE ARKit Sim3 cm", 2),
    ("failed_pairs", "failed pairs", 0)]
WIN_COLUMNS = [("ate_pgt_cm", "ATE pgt"), ("rpe_step_cm", "RPE step cm"), ("rpe_step_deg", "RPE step deg"),
               ("ate_arkit_se3_cm", "ATE ARKit SE3")]


def from_scratch_section(rows: list[dict]) -> str:
    """The separately reported re-tracked run next to the cached baseline of its segments."""
    segments = [r["segment"] for r in rows if r["variant"] == FROM_SCRATCH]
    if not segments:
        return ""
    shown = [dict(r, variant=FROM_SCRATCH_LABEL if r["variant"] == FROM_SCRATCH else f"{BASELINE} (cached)")
             for r in rows if r["segment"] in segments and r["variant"] in (BASELINE, FROM_SCRATCH)]
    return f"""
## Re-tracked from scratch (not the same query points)

`{FROM_SCRATCH_FILE}` is the output of this repository's `scripts/track.py` (CoTracker3 online)
run end to end. It selects its own query points, so this row differs from the cached
`{BASELINE}` row in the points tracked as well as in the run; it is not counted in the
wins / losses above. It shows what a fresh run of the tracking script gives, not which
tracker is better.

{oc.md_table(shown, POSE_COLUMNS + [("n_tracks", "tracks", 0),
                                    ("usable_median", "usable / frame (median)", 0),
                                    ("inlier_ratio_median", "inlier ratio", 3)])}
"""


def write_markdown(capture: str, rows: list[dict], path: Path) -> None:
    every_row, rows = rows, [r for r in rows if r["variant"] != FROM_SCRATCH]
    pose = oc.md_table(rows, POSE_COLUMNS)
    stats = oc.md_table(rows, [
        ("segment", "segment", 0), ("variant", "tracker", 0), ("n_tracks", "tracks", 0),
        ("visible_median", "visible / frame (median)", 0), ("visible_min", "visible / frame (min)", 0),
        ("usable_median", "usable / frame (median)", 0), ("usable_min", "usable / frame (min)", 0),
        ("track_length_median", "track length (median frames)", 0),
        ("shared_median", "shared points / pair", 0), ("median_inliers", "inliers / pair", 0),
        ("inlier_ratio_median", "inlier ratio", 3), ("residual_median_mm", "inlier residual mm", 2)])
    present = list(dict.fromkeys(r["variant"] for r in rows))
    wins = (oc.wins_table(rows, BASELINE, WIN_COLUMNS)
            if BASELINE in present and len(present) > 1 else
            "Only one tracker's tracks were found, so there is nothing to compare yet.")
    offline = [r for r in rows if r["variant"] in OFFLINE]
    offline_wins = ""
    if "cotracker3_offline" in present and len({r["variant"] for r in offline}) > 1:
        offline_wins = f"""
## Wins / losses among the offline trackers, against `cotracker3_offline` (lower is a win)

All three ran offline on the same query points, so this comparison is like for like in
mode; the input resolution still differs (384x512 against 256x256).

{oc.wins_table(offline, "cotracker3_offline", WIN_COLUMNS)}
"""
    path.write_text(f"""# {capture}: point trackers

Written by `scripts/exp_trackers.py`. Only the tracks change; depth (LiDAR), point filters,
solver and chaining are the default setting. Trackers found: {", ".join(f"`{p}`" for p in present)}.

{oc.REFERENCE_NOTE}

**What is like for like.** All trackers in the tables of this file follow the same query
points, except a run marked "re-tracked from scratch" in a last section of its own.
`{BASELINE}` is
the pipeline default: *online* (each frame is tracked from past frames only), 384x512 input.
`cotracker3_offline`, `tapir` (BootsTAPIR) and `locotrack` ran *offline* (the whole clip at
once, future included), so those three are compared in the same mode, and
`cotracker3_offline` against `{BASELINE}` is the same model in the two modes. Still not
equal: BootsTAPIR and LocoTrack ran at their demo resolution of 256x256, CoTracker3 at
384x512; and the offline CoTracker3 run tracks forward from each query frame only, the
other two in both directions. A row is present only if its tracks file is in the cache.

## Pose accuracy

{pose}

## Wins / losses against `{BASELINE}` (lower is a win)

{wins}
{offline_wins}
## Track statistics (no reference needed)

"visible" = the tracker's own visible flag; "usable" = observations that also pass the depth
filters; "shared" = points usable in both frames of a pair; "inlier ratio" = share of those
that RANSAC keeps (3 cm threshold); "inlier residual" = their median 3D misfit. The visible
flag is each tracker's own rule, so the counts are not the same quantity across trackers.

{stats}
{from_scratch_section(every_row)}""")


def main(argv: list[str] | None = None) -> int:
    parser = oc.parser(__doc__)
    parser.add_argument("--tracks", action="append", default=[], metavar="NAME=FILE",
                        help="add or replace a variant, e.g. mytracker=tracks_my.npz")
    args = parser.parse_args(argv)
    variants = {**VARIANTS, FROM_SCRATCH: FROM_SCRATCH_FILE}
    for item in args.tracks:
        name, _, file_name = item.partition("=")
        if not file_name:
            parser.error("--tracks takes NAME=FILE")
        variants[name] = file_name
    cfg = io.load_capture_config(args.capture)
    rows = []
    for segment in oc.segments_of(cfg, args.segments):
        rows += run_segment(cfg["name"], segment, variants)
    if not rows:
        print("nothing to report: no tracks found")
        return 1
    folder = oc.out_dir(cfg["name"])
    oc.write_csv(rows, folder / "trackers.csv")
    write_markdown(cfg["name"], rows, folder / "trackers.md")
    oc.bar_figure([r for r in rows if r["variant"] != FROM_SCRATCH], [("ate_pgt_cm", "ATE vs Pi3X pseudo-GT, Sim3 (cm)"),
                         ("ate_arkit_se3_cm", "ATE vs ARKit, SE3 (cm)"),
                         ("usable_median", "usable points per frame (median)")],
                  folder / "trackers.png",
                  f"{cfg['name']}: trackers on the same query points (cotracker3 = online, the others offline; "
                  f"references are not ground truth)")
    print(f"wrote {folder / 'trackers.md'}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
